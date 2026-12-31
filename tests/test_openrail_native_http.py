"""In-process OpenRAIL HTTP requests; never targets a running web service."""
import asyncio
import logging
import threading
from types import SimpleNamespace as NS
import pytest
import numpy as np

pytest.importorskip('client.core.vla_client')
from client.core.vla_client import VLAClient
from client.robots.robot_proxy import RobotProxy
from ml_collections import ConfigDict
from web_client import server


async def post(path):
    received = []
    async def send(event):
        received.append(event)
    async def receive():
        return {'type': 'http.request', 'body': b'', 'more_body': False}
    await server.app({'type':'http', 'asgi':{'version':'3.0','spec_version':'2.4'},
                      'http_version':'1.1','method':'POST', 'scheme':'http','path':path,
                      'headers':[], 'query_string':b'', 'root_path':''}, receive, send)
    assert received[0]['status'] == 200, received


def test_native_reset_control_stop(monkeypatch):
    async def run():
        cfg = ConfigDict({'action_layout': {'arm': {'start':0, 'end':14, 'policy':'gradual'},
                          'gripper': {'start':14, 'end':16, 'policy':'stepwise'}},
            'reviewed_reset': dict(mapping_source='fixture', limits_source='fixture', route_source='fixture',
                lower_rad=[-1.]*14, upper_rad=[1.]*14, start_rad=[0.]*14, start_tolerance_rad=[.001]*14,
                target_rad=[.0003]*14, waypoints_rad=[], durations_s=[.15])})
        proxy = RobotProxy('tianji', cfg, robot_module='tianji_offline_worker', startup_timeout=8)
        try:
            v = VLAClient.__new__(VLAClient)
            v.robot = proxy
            v.logger = logging.getLogger(__name__)
            v.is_running = True
            v.is_control_thread_running = v.is_observe_thread_running = v.is_inference_thread_running = False
            v._control_execution_lock = threading.Lock()
            v._inference_execution_lock = threading.Lock()
            v._clear_raw_observe_queue = lambda: None
            v.inference_thread = v.control_thread_timer = NS(is_alive=lambda: True)
            v.task_language_manager = NS(new_task=lambda:None)
            v.visualize_server = NS(vis_global_step=1)
            v.config = NS(record=NS(switch=False),language=NS(auto_mode=False),controller=NS(period=3.75))
            v.realtime_data_manager = NS(avg_infer_time=.0, clear=lambda:None, interrupt_wait_for_next=lambda:None,
                get_action_fitted=lambda: (np.array([.0004]*14+[.2,.2]),None,None,None), get_prob_progress=lambda:None)
            for k,val in dict(vla_client=v, robot=proxy, running=True, paused=False).items():
                monkeypatch.setattr(server.client_state,k,val)
            assert proxy.history() == []
            await post('/api/client/control/reset')
            history = proxy.history()
            assert history[0]=='BEGIN' and history[-1]=='END' and history.count('BEGIN')==1
            assert 'GRIP' not in history and len(history)>4
            np.testing.assert_allclose(history[-2], [.0003]*14)
            v.is_observe_thread_running = v.is_inference_thread_running = True
            for on in (True,False):
                await post('/api/client/control/start')
                for _ in range(100):
                    await asyncio.sleep(.01)
                    if v.is_control_thread_running == on: break
                assert v.is_control_thread_running == on
                if on:
                    v._control_thread_fun()
                    for _ in range(100):
                        await asyncio.sleep(.01)
                        if 'GRIP' in proxy.history(): break
                    assert 'GRIP' in proxy.history()
            await asyncio.sleep(.15)
            history = proxy.history()
            assert history.count('BEGIN') == history.count('END') == 2 and history[-1]=='END'
            assert [.0004]*14 in history
            proxy.control_robot([.0005]*14+[.2,.2])
            await asyncio.sleep(.1)
            assert proxy.history()==history
        finally:
            proxy.close()
    asyncio.run(run())


def test_real_vla_fit_without_robot_or_model(monkeypatch):
    import io
    import time
    from adapters.openrail.box600_vla import bind
    from adapters.openrail import box600_scheduler_backend as backend
    from test_box600_scheduler_backend import fixture
    cfg, frame = fixture()
    v = VLAClient.__new__(VLAClient)
    v.config = server.get_client_config()
    v.config.vision.history_frame = False
    v.config.controller.gripper_offset = 0
    v.logger = logging.getLogger(__name__)
    v.realtime_data_manager = server.RealtimeDataManager(v.config.rdm)
    v.inter_chunk_fuser = server.InterChunkFuser(config=v.config.inter_chunk)
    v.intra_chunk_smoother = server.IntraChunkSmoother(config=v.config.intra_chunk)
    v.is_control_thread_running = v.is_inference_thread_running = v.is_observe_thread_running = False
    from conf.robots_conf import get_tianji_config
    v.intra_chunk_smoother.set_action_layout(action_layout=get_tianji_config().action_layout)
    v.observe_period = 1.0 / v.config.controller.raw_fps
    v.robot = NS(get_joint_indices=lambda:list(range(14)), get_step_indices=lambda:[14,15])
    v.task_language_manager = NS(get_current_language=lambda:'fixture')
    v._process_image = lambda _: {}
    payload = np.tile(np.array([.01]*14+[.02,.02], dtype='<f4'),(50,1))
    monkeypatch.setattr(backend, 'read_exact', lambda *_: payload.tobytes())
    bind(v, cfg, NS(stdin=io.BytesIO(),stdout=None), seed=1)
    v.is_inference_thread_running = True
    for _ in range(7):
        frame['ref_timestamp'] = time.monotonic_ns()
        data, _ = v._process_data(frame)
        v.realtime_data_manager.add_observe_data(data)
    v._inference_first()
    assert v._box600_binding['latest'] is not None
    assert v.realtime_data_manager.action_chunks.shape[0]==16
    assert v.realtime_data_manager.action_chunk_fitted.shape[0]==16

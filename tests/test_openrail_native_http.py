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


async def post(path, body=b'', expected=200):
    received = []
    async def send(event):
        received.append(event)
    async def receive():
        return {'type': 'http.request', 'body': body, 'more_body': False}
    await server.app({'type':'http', 'asgi':{'version':'3.0','spec_version':'2.4'},
                      'http_version':'1.1','method':'POST', 'scheme':'http','path':path,
                      'headers':[(b'content-type', b'application/json')], 'query_string':b'', 'root_path':''}, receive, send)
    assert received[0]['status'] == expected, received


def test_native_reset_control_stop(monkeypatch):
    async def run():
        cfg = ConfigDict({'action_layout': {'arm': {'start':0, 'end':14, 'policy':'gradual'},
                          'gripper': {'start':14, 'end':16, 'policy':'stepwise'}},
            'reviewed_reset': dict(mapping_source='fixture', limits_source='fixture', route_source='fixture',
                lower_rad=[-1.]*14, upper_rad=[1.]*14, start_rad=[0.]*14, start_tolerance_rad=[.001]*14,
                target_rad=[.0003]*14, waypoints_rad=[], durations_s=[.20])})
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
            # One policy tick is acceleration shaped, not an instantaneous snap.
            ticks = [q for q in history[history.index('END')+1:] if isinstance(q, list)]
            assert len(ticks) == 2
            np.testing.assert_allclose(ticks[0], [.0003]*14)
            assert all(.0003 < q <= .0004 for q in ticks[-1])
            proxy.control_robot([.0005]*14+[.2,.2])
            await asyncio.sleep(.1)
            assert proxy.history()==history
        finally:
            proxy.close()
    asyncio.run(run())


@pytest.mark.parametrize('stop', ['preparing', 'disconnect', 'cancel'])
def test_field_native_reset_cancel(monkeypatch, stop):
    from adapters.openrail.field_control import NativeControls
    from adapters.openrail.motion_limits import settings
    from test_f5_interpolated_reset import candidate, checked

    async def run():
        c = candidate()
        preset = checked(c)
        from conf.robots_conf import get_tianji_config
        cfg = get_tianji_config()
        cfg.reviewed_reset = preset
        cfg.field_authority = 'reset'
        cfg.motion_profiles = settings()
        cfg.async_reset = True
        proxy = RobotProxy('tianji', cfg, robot_module='tianji_offline_worker', startup_timeout=8)
        try:
            page = object()
            v = NS(robot=proxy, is_control_thread_running=False, is_inference_thread_running=False,
                   is_observe_thread_running=True, thread_status={}, stop_control=proxy.pause_controls,
                   reset=lambda: None)
            for k, val in dict(vla_client=v, robot=proxy, running=True, paused=False, ws_clients={page}).items():
                monkeypatch.setattr(server.client_state, k, val)
            messages = []
            async def broadcast(payload):
                messages.append(payload['data']['message'])
            monkeypatch.setattr(server, '_broadcast_to_web', broadcast)
            for key in ('_client_control_reset','_bg_toggle_control_and_broadcast'):
                monkeypatch.setattr(server, key, getattr(server, key))
            controls = NativeControls(server, preset, False)
            if stop == 'preparing':
                def cancel_early():
                    assert controls.busy
                    controls.cancel.set()
                v.reset = cancel_early
            import json
            await post('/api/client/control/reset', expected=409)
            assert proxy.history() == []
            await post('/api/client/control/reset', json.dumps({'source': c.digest}).encode())
            if stop == 'preparing':
                assert not controls.busy and proxy.history() == []
                return
            for _ in range(80):
                if len(proxy.history()) > 3 or not controls.busy:
                    break
                await asyncio.sleep(.025)
            if stop == 'disconnect':
                server.client_state.ws_clients.clear()
            else:
                controls.cancel.set()
            assert controls.task is not None
            await asyncio.wait_for(controls.task, 5)
            assert controls.fault is None, messages
            assert '停稳并释放' in messages[-1]
            history = proxy.history()
            assert history[0]=='BEGIN' and history[-1]=='END' and 'GRIP' not in history
            assert 4 < len(history) < 100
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

@pytest.mark.parametrize('missing', [False, True])
def test_bound_native_infer_start_stop(monkeypatch, missing):
    import io
    import time
    from adapters.openrail.box600_handoff_web import install_execution
    from adapters.openrail import box600_scheduler_backend as backend
    from test_box600_scheduler_backend import fixture
    from conf.robots_conf import get_tianji_config

    async def run():
        cfg, frame = fixture()
        robot = RobotProxy('tianji', get_tianji_config(), robot_module='tianji_offline_worker', startup_timeout=8)
        try:
            v = VLAClient.__new__(VLAClient)
            v.robot = robot
            v.config = server.get_client_config()
            v.config.vision.history_frame = False
            v.config.record.switch = False
            v.config.language.auto_mode = False
            v.show_thread_lock = threading.Lock()
            v.config.controller.gripper_offset = 0
            v.logger = logging.getLogger(__name__)
            v.realtime_data_manager = server.RealtimeDataManager(v.config.rdm)
            v.inter_chunk_fuser = server.InterChunkFuser(config=v.config.inter_chunk)
            v.intra_chunk_smoother = server.IntraChunkSmoother(config=v.config.intra_chunk)
            v.intra_chunk_smoother.set_action_layout(action_layout=robot.config.action_layout)
            v.is_control_thread_running = v.is_inference_thread_running = v.is_observe_thread_running = False
            v.observe_period = 1.0 / v.config.controller.raw_fps
            v.task_language_manager = NS(get_current_language=lambda:'fixture',new_task=lambda:None)
            v._process_image = lambda _: {}
            v._control_execution_lock = threading.Lock()
            v.inference_thread = NS(is_alive=lambda: True)
            timer_stopped = threading.Event()
            v.control_thread_timer = NS(is_alive=lambda: not timer_stopped.is_set(),
                                        stop=lambda timeout: timer_stopped.set())
            v.visualize_server = NS(vis_global_step=1)
            payload = np.tile(np.array([.0001]*14+[.02,.02], dtype='<f4'),(50,1))
            monkeypatch.setattr(backend,'read_exact',lambda *_:payload.tobytes())
            monkeypatch.setattr(server.client_state,'vla_client',None)
            monkeypatch.setattr(server,'_ensure_vla_client_created',lambda:v)
            install_execution(server,contract=cfg,predictor=NS(stdin=io.BytesIO(),stdout=None),seed=1)
            assert server._ensure_vla_client_created() is v
            for k,val in dict(vla_client=v, robot=robot, running=True, paused=False).items():
                monkeypatch.setattr(server.client_state,k,val)
            v.is_observe_thread_running=True
            await post('/api/client/infer/start')
            await asyncio.sleep(.05)
            assert v.is_inference_thread_running
            for _ in range(7):
                frame['ref_timestamp'] = time.monotonic_ns()
                data,_ = v._process_data(frame)
                v.realtime_data_manager.add_observe_data(data)
            v._inference_first()
            assert robot.history()==[]
            await post('/api/client/control/start')
            await asyncio.sleep(.03)
            assert v.is_control_thread_running
            in_flight = None
            entered, release = threading.Event(), threading.Event()
            if missing:
                def blocked(*_):
                    entered.set()
                    assert release.wait(2)
                    return payload.tobytes()
                monkeypatch.setattr(backend, 'read_exact', blocked)
                frame['ref_timestamp'] = time.monotonic_ns()
                next_data,_ = v._process_data(frame)
                in_flight = asyncio.create_task(asyncio.to_thread(v._request_inference, next_data))
                assert await asyncio.to_thread(entered.wait, 1)
                m=v.realtime_data_manager
                m.mode='control'
                m.action_chunk_index=m.action_chunk_fitted.shape[1]-2
            v._control_thread_fun()
            await asyncio.sleep(.1)
            assert 'GRIP' in robot.history()
            if missing:
                with pytest.raises(TimeoutError, match='exhausted'):
                    v._control_thread_fun()
                # Control stops on exhaustion; Infer can still produce a fresh block.
                assert timer_stopped.is_set() and v.is_inference_thread_running
                assert v._box600_binding['latest'] is None
                assert in_flight is not None
                release.set()
                assert await in_flight is None
            else:
                await post('/api/client/control/start')
                await asyncio.sleep(.1)
            assert not v.is_control_thread_running
            h=robot.history()
            assert h[0]=='BEGIN' and h[-1]=='END' and sum(isinstance(x,list) for x in h)==2
            await asyncio.sleep(.1)
            assert robot.history()==h
        finally:
            robot.close()
    asyncio.run(run())

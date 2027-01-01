"""MD integration test. Actual RobotProxy with only a simulated device boundary."""
import asyncio
import io
import json
import math
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np
from adapters.openrail.box600_field import field_contract
from adapters.openrail.box600_vla import bind
from adapters.openrail.field_control import NativeControls
from adapters.openrail.box600_live_diagnostic import TIMING
from conf.robots_conf import get_tianji_config
from client.robots.robot_proxy import RobotProxy


async def run(folder, cancel):
    cfg = get_tianji_config()
    route = json.loads((folder/'offline/config.json').read_text())['robots']['tianji']['reviewed_reset']
    cfg.reviewed_reset = route
    cfg.field_authority = 'both'
    cfg.async_reset = True
    prof = dict(speed_deg_s=math.degrees(1.),accel_deg_s2=math.degrees(2.))
    cfg.motion_profiles = dict(policy=prof, reset=prof)
    cfg.test_feedback = route['target_rad']
    doc = field_contract((folder/'offline/robot.ini').read_bytes())
    doc['execution_steps'] = 10
    raw = np.fromfile(folder/'actions.f32', '<f4', count=800)
    proxy = RobotProxy('tianji', cfg, robot_module='tianji_offline_worker', startup_timeout=12)
    try:
        v = NS(robot=proxy, is_control_thread_running=False, is_observe_thread_running=False,
               is_inference_thread_running=False, config=NS(vision=NS(history_frame=False)),
               realtime_data_manager=NS(update_action_chunk_fitted=None),
               _process_data=lambda f: (dict(type='vla_obs',ref_timestamp=f['ref_timestamp'],loc_timestamp=1.),{}),
               start_control=None, start_inference=lambda: setattr(v,'is_inference_thread_running',True),
               stop_inference=lambda: setattr(v,'is_inference_thread_running',False))
        def stop():
            v.is_control_thread_running=False
            proxy.pause_controls()
        v.stop_control=stop
        async def log(message): print(message)
        server=NS(client_state=NS(ws_lock=threading.Lock(),ws_clients={1}),reset_resume_lock=asyncio.Lock(),
                  _start_control=lambda v:v.start_control(),_stop_control=lambda v:v.stop_control(),
                  _broadcast_to_web=log,_status_payload=lambda v,t,**kw:t)
        ctrl=NativeControls(server,np.array(route['target_rad']),route,True)
        bind(v,doc,NS(stdin=io.BytesIO(),stdout=None),seed=2,window=True)
        v.is_observe_thread_running=True
        v.start_inference()
        obs={'obs.state':np.array(route['target_rad']+[1.,1.]),'ref_timestamp':time.monotonic_ns(),
             'readonly_evidence':{'timing':{k:{'reused':False} for k in TIMING}},
             **{'cam.'+k:np.zeros((360,640,3),np.uint8) for k in ('head','hand_left','hand_right')}}
        with patch('adapters.openrail.box600_scheduler_backend.read_exact',return_value=raw.tobytes()):
            assert v._request_inference(v._process_data(obs)[0]) is None
        assert not proxy.history()
        await ctrl.control(v)
        assert v.is_control_thread_running, ctrl.notice
        for _ in range(100):
            await asyncio.sleep(.08)
            await ctrl.poll_window(v)
            if not v.is_control_thread_running: break
            if cancel and v._box600_binding['window']['sent']>=3:
                await ctrl.control(v)
                break
        h=proxy.history()
        result=v._box600_binding['window']
        print('test device only',result,len(h))
        assert not v.is_control_thread_running and result['released']
        assert h[0]=='BEGIN' and h[-1]=='END' and h.count('BEGIN')==h.count('END')==1 and 'GRIP' not in h
        if cancel: assert result['cancelled'] and result['sent']<80
        else: assert result['arrived'] and result['sent']==80
        await asyncio.sleep(.2)
        assert proxy.history()==h
    finally:
        proxy.close()


if __name__ == '__main__':
    for cancel in (True,False):
        asyncio.run(run(Path(sys.argv[1]),cancel))

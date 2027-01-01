"""Run on MD against a saved model reply stream, isolated RobotProxy, no hardware."""
import asyncio
import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np
from ml_collections import ConfigDict
from web_client import server
from client.robots.robot_proxy import RobotProxy
from client.core.visualize_server import VisualizeServer
from conf.robots_conf import RobotType
from adapters.openrail.box600_field import field_contract
from adapters.openrail.box600_handoff_web import install_execution
from adapters.openrail.field_control import NativeControls


class Sink:
    def write(self, payload):
        assert payload.startswith(b'F5 ') and len(payload)>2_000_000

    def flush(self):
        pass


async def run(folder):
    cfg = ConfigDict(json.loads((folder/'offline/config.json').read_text()), allow_dotted_keys=True, type_safe=False)
    del cfg.robots.type
    cfg.robots.type = RobotType.TIANJI
    cfg.visualize.port = 18765
    state = server.client_state
    state.config = cfg
    robot = cfg.robots.tianji
    robot.test_rolling = True
    robot.test_feedback = robot.reviewed_reset.target_rad
    robot.field_authority = 'both'
    robot.motion_profiles.policy.speed_deg_s = float(np.degrees(1.))
    robot.motion_profiles.policy.accel_deg_s2 = float(np.degrees(2.))
    contract = field_contract((folder/'offline/robot.ini').read_bytes())
    contract['execution_steps'] = 10
    data = np.fromfile(folder/'actions.f32','<f4').reshape(-1,50,16)
    replies = iter(data)
    def reply(*args):
        time.sleep(.078)
        raw = next(replies)
        if '--fixture' in sys.argv:
            # Deliberately small synthetic motion to test the lifecycle independently
            # of whether the recorded, non-reactive F5 start predictions can track.
            raw = np.tile(np.asarray(robot.test_feedback+[.095,.095],dtype='<f4'),(50,1))
            raw[:,0] += .0008*np.sin(np.arange(50)*.2+time.monotonic())
        return raw.tobytes()
    reader.side_effect = reply
    async def quiet(_): pass
    server._broadcast_to_web = quiet
    server._create_robot = lambda kind, conf: RobotProxy('tianji',conf,robot_module='tianji_offline_worker',startup_timeout=12)
    VisualizeServer.kill_port = lambda *_:None
    state.ws_clients = {1}
    controls = NativeControls(server,np.array(robot.test_feedback),robot.reviewed_reset,True)
    install_execution(server, contract=contract, predictor=NS(stdin=Sink(),stdout=None), seed=200002000)
    v = server._ensure_vla_client_created()
    state.running = True
    rdm = v.realtime_data_manager
    async def wait(condition):
        for _ in range(250):
            if condition(): return
            if v._box600_binding['fault']: break
            await asyncio.sleep(.02)
        raise AssertionError((v._box600_binding['fault'],v.inference_error,controls.notice,rdm.infer_count))
    try:
        v.start_observe()
        await wait(lambda: 'reset_sample' in v._box600_binding)
        await server._bg_toggle_infer_and_broadcast(v)
        await wait(lambda: rdm.infer_count >= 3 and v._box600_binding['latest'])
        assert not v.robot.history()
        before = rdm.infer_count
        await server._bg_toggle_control_and_broadcast(v)
        await wait(lambda: v.is_control_thread_running)
        await wait(lambda: rdm.infer_count>=before+7)
        assert v.is_control_thread_running
        await server._bg_toggle_control_and_broadcast(v)
        assert not v.is_control_thread_running
        after = rdm.infer_count
        history = v.robot.history()
        await wait(lambda: rdm.infer_count>=after+2)
        assert v.robot.history()==history
        targets = np.array([x for x in history if isinstance(x,list)])
        print('RESULT',dict(infer_counts=[before,after,rdm.infer_count],targets=len(targets),begin=history.count('BEGIN'),end=history.count('END'),errors=v.inference_error_count,distinct=len(np.unique(targets,axis=0))))
        assert history[0]=='BEGIN' and history[-1]=='END' and history.count('BEGIN')==history.count('END')==1
        assert len(np.unique(targets,axis=0))>10 and not v.inference_error_count
    finally:
        v.close()


if __name__=='__main__':
    with patch('adapters.openrail.box600_scheduler_backend.read_exact', side_effect=lambda *_: None) as reader:
        asyncio.run(run(Path(sys.argv[1])))

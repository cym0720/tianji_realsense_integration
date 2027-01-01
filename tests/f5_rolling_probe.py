"""Run on MD against a saved model reply stream, isolated RobotProxy, no hardware."""
import asyncio
import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np
import yaml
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


async def run(folder, predictor=None):
    cfg = ConfigDict(json.loads((folder/'offline/config.json').read_text()), allow_dotted_keys=True, type_safe=False)
    del cfg.robots.type
    cfg.robots.type = RobotType.TIANJI
    field = yaml.safe_load(Path('configs/robots/tianji/box600-f5-field.yaml').read_text())
    cfg.controller.update(field['controller'])
    cfg.visualize.port = 18765
    state = server.client_state
    state.config = cfg
    robot = cfg.robots.tianji
    robot.test_rolling = True
    robot.test_feedback = list(robot.reviewed_reset.target_rad)
    if '--off-start' in sys.argv:
        robot.test_feedback[0] += .01  # Outside the old F5 gate, inside the device tracking limit.
    robot.field_authority = 'both'
    contract = field_contract((folder/'offline/robot.ini').read_bytes(), rolling=True)
    robot.motion_profiles.policy.update(contract['motion_profiles']['policy'])
    data = np.fromfile(folder/'actions.f32','<f4').reshape(-1,50,16)
    ms = np.full(len(data),78.)
    if '--capture' in sys.argv:
        with np.load(sys.argv[sys.argv.index('--capture')+1]) as capture:
            # Stress the transition to a separate static recording when crossing the capture end.
            if 'q' in capture:
                robot.test_feedback = capture['q'][0,:14].tolist()
            data = np.concatenate([capture['actions'], data])
            ms = np.concatenate([capture['ms'], ms])
    if '--speed' in sys.argv:
        cfg.controller.speed = float(sys.argv[sys.argv.index('--speed')+1])
    length = int(sys.argv[sys.argv.index('--chunks')+1]) if '--chunks' in sys.argv else 7
    replies = iter(zip(data,ms))
    def reply(*args):
        raw, delay = next(replies)
        time.sleep(delay/1000.)
        if '--fixture' in sys.argv:
            # Deliberately small synthetic motion to test the lifecycle independently
            # of whether the recorded, non-reactive F5 start predictions can track.
            raw = np.tile(np.asarray(robot.test_feedback+[.095,.095],dtype='<f4'),(50,1))
            raw[:,0] += .0008*np.sin(np.arange(50)*.2+time.monotonic())
        return raw.tobytes()
    if predictor is None:
        reader.side_effect = reply
    else:
        robot.test_rgb = str(folder.resolve())
        robot.test_paired = '--mismatched' not in sys.argv
        print('MODEL INPUT', 'recorded RGB + same-frame state' if robot.test_paired else
              'negative control: recorded RGB + unrelated actuator feedback')
    from adapters.openrail import box600_scheduler_backend as backend
    decode = backend.decode
    gaps = []
    def trace_decode(raw, state, contract):
        targets, checks = decode(raw, state, contract)
        gaps.append(max(map(abs,checks['first_delta_rad'])))
        if checks['gripper_uncalibrated_targets'] or checks['joint_limit_violations']:
            print('REJECT',getattr(reader,'call_count',None),checks['gripper_uncalibrated_targets'][:2],
                  checks['joint_limit_violations'][:2])
        return targets, checks
    backend.decode = trace_decode
    async def quiet(_): pass
    if '--browser' not in sys.argv:
        server._broadcast_to_web = quiet
    server._create_robot = lambda kind, conf: RobotProxy('tianji',conf,robot_module='tianji_offline_worker',startup_timeout=12)
    VisualizeServer.kill_port = lambda *_:None
    if '--browser' not in sys.argv:
        state.ws_clients = {1}
    controls = NativeControls(server,robot.reviewed_reset,True)
    install_execution(server, contract=contract, predictor=predictor or NS(stdin=Sink(),stdout=None))
    if '--browser' in sys.argv:
        from f5_browser_server import exercise
        robot.test_control_error = '--fault' in sys.argv
        try:
            await exercise(server, controls, cfg)
        finally:
            print('FIRST_DELTA',len(gaps),max(gaps,default=None),'speed',cfg.controller.speed)
        assert gaps and np.isfinite(gaps).all()
        return
    v = server._ensure_vla_client_created()
    state.running = True
    rdm = v.realtime_data_manager
    verified = 0
    if '--verify-capture' in sys.argv:
        assert '--capture' in sys.argv and '--fixture' not in sys.argv and predictor is None
        fit = v.intra_chunk_smoother.process
        def check_fit(timestamps, actions, **kwargs):
            nonlocal verified
            expected = data[verified]
            assert actions.shape == (16, 50)
            np.testing.assert_array_equal(actions[:14].T, expected[:, :14])
            ticks = np.rint(expected[:, 14:].astype(float) * 1000 / .095)
            np.testing.assert_array_equal(actions[14:].T, (ticks / 1000).astype('f4'))
            np.testing.assert_allclose(timestamps, np.arange(50)/25., atol=1e-6)
            result = fit(timestamps, actions, **kwargs)
            verified += 1
            return result
        v.intra_chunk_smoother.process = check_fit
    consumed = set()
    take = rdm.get_action_fitted
    def trace(mode='control'):
        result = take(mode=mode)
        if mode=='control' and result[0] is not None:
            consumed.add(rdm.infer_count)
        return result
    rdm.get_action_fitted = trace
    async def wait(condition):
        for _ in range(250 + 16*length):
            if condition(): return
            if v._box600_binding['fault'] or v.inference_error_count: break
            await asyncio.sleep(.02)
        raise AssertionError((v._box600_binding['fault'],v.inference_error,controls.notice,rdm.infer_count))
    try:
        v.start_observe()
        await wait(lambda: 'reset_sample' in v._box600_binding)
        await server._bg_toggle_infer_and_broadcast(v)
        await wait(lambda: rdm.infer_count >= 3 and v._box600_binding['latest'])
        assert not v.robot.history()
        if '--verify-capture' in sys.argv:
            with np.load(sys.argv[sys.argv.index('--capture')+1]) as capture:
                count = len(capture['actions'])
            assert length == count
            await wait(lambda: verified >= count)
            assert not v.robot.history() and not v.inference_error_count
            print('VERIFIED', count, 'rows', count*50, 'joint values', count*50*14,
                  'gripper values', count*50*2, 'speed', cfg.controller.speed, 'control off')
            return
        before = rdm.infer_count
        await server._bg_toggle_control_and_broadcast(v)
        assert not controls.notice, controls.notice
        await wait(lambda: v.is_control_thread_running)
        await wait(lambda: rdm.infer_count>=before+length)
        assert v.is_control_thread_running
        await server._bg_toggle_control_and_broadcast(v)
        assert not v.is_control_thread_running
        after = rdm.infer_count
        history = v.robot.history()
        await wait(lambda: rdm.infer_count>=after+2)
        assert v.robot.history()==history
        targets = np.array([x for x in history if isinstance(x,list)])
        offset = float(abs(targets[0]-robot.reviewed_reset.target_rad).max())
        if '--off-start' in sys.argv:
            assert offset > .002 and np.allclose(targets[0],robot.test_feedback)
        print('RESULT',dict(start_offset_rad=offset,speed=cfg.controller.speed,consumed=len(consumed),peak_rad=float(abs(targets-targets[0]).max()),infer_counts=[before,after,rdm.infer_count],targets=len(targets),begin=history.count('BEGIN'),end=history.count('END'),errors=v.inference_error_count,distinct=len(np.unique(targets,axis=0))))
        assert history[0]=='BEGIN' and history[-1]=='END' and history.count('BEGIN')==history.count('END')==1
        assert len(consumed)>1 and len(np.unique(targets,axis=0))>10 and not v.inference_error_count
    finally:
        v.close()


if __name__=='__main__':
    if '--model' in sys.argv:
        import os
        import subprocess as sp
        from adapters.openrail.box600_field import BUNDLE, read_exact, warmup
        model = Path((BUNDLE/'checked-model-path').read_text().strip())
        env = {k:v for k,v in os.environ.items() if k not in ('PYTHONPATH','VIRTUAL_ENV')}
        cmd = ['bash','-c','source "$1/setup.sh" && exec "$2" -Bu "$1/eval30_val60_gpu7/predict.py"',
               'predictor',str(model),str(BUNDLE/'box600-locked/bin/python')]
        reader = None
        with sp.Popen(cmd,env=env,stdin=sp.PIPE,stdout=sp.PIPE) as model_process:
            try:
                assert read_exact(model_process.stdout,6,180)==b'READY\n'
                warmup(model_process)
                asyncio.run(run(Path(sys.argv[1]), model_process))
            finally:
                model_process.terminate()
    else:
        with patch('adapters.openrail.box600_scheduler_backend.read_exact') as reader:
            asyncio.run(run(Path(sys.argv[1])))

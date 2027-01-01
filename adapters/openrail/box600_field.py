"""Field launcher. One OpenRAIL worker, owned SSH master, no automatic Observe or motion."""
import hashlib
import os
from contextlib import contextmanager, closing
from pathlib import Path
import subprocess as sp
import tempfile
import time
import re
import signal
import numpy as np
import yaml
from .pi05_box600 import read_exact, load_contract, finite
from robot_integration.controller_client.control import ControllerControlClient

ROOT=Path(__file__).resolve().parents[2]
CFG=ROOT/'configs/robots/tianji'
BUNDLE=ROOT.parent/'pi05-box600'
INI_HASH='bcd94dffae42f70f58744d0380fe9da131888727145c3855b24d3920b3581b47'


def field_contract(raw):
    if hashlib.sha256(raw).hexdigest()!=INI_HASH:
        raise RuntimeError('在役 robot.ini 已变化，需重新核对限位及零位')
    text=raw.decode('ascii','replace')
    limits=[]
    axes=[]
    for arm in range(2):
        for axis in range(7):
            section=text.split(f'[R.A{arm}.L{axis}.BASIC]',1)[1].split('[',1)[0]
            def value(name): return float(re.search(r'^'+name+r'=(.*)$',section,re.M)[1])
            if value('EncOffset') or value('SensorOffset'):
                raise ValueError('unexpected encoder or sensor offset')
            axes.append((value('VelMax'),value('AccMax')))
            limits.append(np.deg2rad([value('LimitNeg'),value('LimitPos')]).tolist())
    doc=yaml.safe_load((CFG/'f5-registers.yaml').read_text())
    doc['joints']['limits_rad']=limits
    for side in ('left','right'):
        g=doc['grippers'][side]
        if g['raw']!=[0,1000] or g['meters']!=[0,.095]: raise ValueError('AG-160-95 only')
    from .motion_limits import settings,checked_profiles
    doc['motion_profiles']=checked_profiles(settings(),axes)
    load_contract(doc)
    return doc


@contextmanager
def tunnel():
    with tempfile.TemporaryDirectory(prefix='f5-') as temp:
        sock=temp+'/ssh'
        ssh=['ssh','-F',str(CFG/'ssh_config'),'-o','StrictHostKeyChecking=yes','-S',sock]
        target='tianji-controller'
        master=sp.Popen(ssh+['-M','-N','-o','ExitOnForwardFailure=yes','-o','NumberOfPasswordPrompts=1',
                             '-L','127.0.0.1:5762:127.0.0.1:5762',target])
        try:
            for _ in range(600):
                if master.poll() is not None: raise RuntimeError('SSH 转发未建立')
                if Path(sock).exists() and sp.run(ssh+['-O','check',target],capture_output=True).returncode==0: break
                time.sleep(.1)
            else: raise TimeoutError('SSH startup timeout')
            with closing(ControllerControlClient().connect()): pass  # HELLO only
            raw=sp.check_output(ssh+['-o','BatchMode=yes',target,'cat /mnt/FUSION/Config/cfg/robot.ini'],timeout=10)
            os.environ['TIANJI_CLOCK_MASTER']=sock
            yield master,field_contract(raw)
        finally:
            os.environ.pop('TIANJI_CLOCK_MASTER',None)
            if master.poll() is None:
                master.terminate()
                try: master.wait(timeout=5)
                except sp.TimeoutExpired: master.kill();master.wait()


def startup_reset_fault():
    # A web process restart must not erase the lower controller's pending move.
    result = sp.run(['ssh','-S',os.environ['TIANJI_CLOCK_MASTER'],'-F',str(CFG/'ssh_config'),
                     '-o','BatchMode=yes','tianji-controller',
                     'cd /mnt/cym-tianji-drag/etc && test ! -e drag.pending.motion'],
                    capture_output=True,timeout=6)
    if result.returncode == 1:
        return '下位机存在未结运动会话，需现场核验并恢复控制权；刷新页面不能解锁'
    if result.returncode:
        return '未读到下位机运动锁状态'
    return None


def warmup(server, model):
    """Compile with the packaged sample before creating the live scheduler."""
    from .field_control import reference
    with np.load(reference(model), allow_pickle=False) as sample:
        state = finite(sample['state'], (16,)).astype('<f4')
        rgb, seed = sample['rgb'], int(sample['seed'].item())
    if rgb.dtype != np.uint8 or rgb.shape != (3, 360, 640, 3):
        raise ValueError('invalid F5 reference RGB')
    start = time.monotonic()
    server.stdin.write(f'F5 {seed}\n'.encode() + state.tobytes() + rgb.tobytes())
    server.stdin.flush()
    finite(np.frombuffer(read_exact(server.stdout, 3200, 180), dtype='<f4'), (800,))
    print('F5 offline warmup discarded, seconds', time.monotonic()-start, flush=True)


def allowed_actions(route, policy, *, workspace=False):
    # Observe and inference never confer a motion lease.
    allowed = {'/api/client/observe/start', '/api/client/stop', '/api/client/infer/start'}
    if route:
        allowed.add('/api/client/control/reset')
        if route.get('f5_route_id') and not policy and not workspace:
            allowed.discard('/api/client/infer/start')
    if policy:
        allowed.add('/api/client/control/start')
    return allowed


def verify_window():
    from robot_integration.motion.recorded_policy_replay import check_profile, check_service, read_limits
    check_service(CFG/'ssh_config', os.environ['TIANJI_CLOCK_MASTER'])
    _, _, velocity, acceleration = read_limits(BUNDLE/'live-box600.MHbEW50V/robot.live.ini')
    check_profile(1., 2., velocity, acceleration)
    if startup_reset_fault():
        raise RuntimeError('未确认下位机运动锁已释放')


def launch(*, reset_candidate=None, workspace=False, window=False):
    if window and not workspace:
        raise ValueError('F5 Control requires workspace')
    port = 9000 if workspace else 19082
    if workspace:
        reset_candidate = 'dynamic'
    import asyncio
    import uvicorn
    from web_client import server
    from fastapi.responses import JSONResponse
    from client.core.visualize_server import VisualizeServer
    from .box600_handoff_web import install_execution
    from contextlib import asynccontextmanager
    camera=BUNDLE/'probe.xLGeRGQn/cameras.box600.field.yaml'
    if not camera.is_file(): raise FileNotFoundError(camera)
    import json
    face=os.environ['BOX600_TASK']
    if face!='F5': raise ValueError('F5 only for this deployment')
    os.environ['conf_file']=f'box600-{face.lower()}-field.yaml'
    prompt=json.loads((CFG/'box600-language.json').read_text())[face][0]
    VisualizeServer.kill_port=lambda *_:None
    # Uvicorn re-raises captured signals after graceful shutdown. Keep the
    # outer ExitStack alive until both children have actually been reaped.
    def shutdown(*_):
        raise SystemExit(0)
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGHUP, shutdown)
    with tunnel() as (master,contract):
        from .field_control import permissions, NativeControls
        if workspace:
            from robot_integration.motion.dynamic_reset import preset
            from .field_control import reference_target
            target = reference_target(BUNDLE,contract)
            xml = Path(os.environ.get('TIANJI_RESET_XML', ROOT/'.reset-model/robot.xml'))
            route = preset(target,contract['joints']['limits_rad'],INI_HASH,xml)
            policy = window
            if window:
                verify_window()
                contract['motion_profiles']['policy'] = dict(speed_deg_s=np.degrees(1.).item(),
                                                            accel_deg_s2=np.degrees(2.).item())
            print('实姿动态回位；启动不动；仅由操作员点击 Reset。',flush=True)
        elif reset_candidate is None:
            target,route,policy=permissions(BUNDLE,CFG,contract,INI_HASH)
        else:
            from .field_control import candidate_plan
            target,route = candidate_plan(reset_candidate, contract, BUNDLE, CFG, INI_HASH)
            print('仅固定 current；启动不动。核对方向、零位和全程间隙，清场后由操作员点击 Reset。', flush=True)
            policy = False
        print('F5_002 reference (controller rad)', target.tolist(), flush=True)
        contract['execution_steps'] = 10
        controls=NativeControls(server,target,route,policy)
        if workspace:
            controls.fault = startup_reset_fault()
        if window:
            controls.verify_window = verify_window
        model=Path((BUNDLE/'checked-model-path').read_text().strip())
        if json.loads((model/'prompts.json').read_text()).get(face)!=prompt:
            raise ValueError('OpenRAIL language differs from model prompt')
        contract['language']={'face':face,'prompt':prompt}
        print('Box600 prompt',face,prompt,flush=True)
        env={k:v for k,v in os.environ.items() if k not in ('PYTHONPATH','VIRTUAL_ENV','SSHPASS','FIELD_SSH_PASSWORD','SSH_ASKPASS','TIANJI_CLOCK_MASTER')}
        cmd=['bash','-c','source "$1/setup.sh" && exec "$2" -Bu "$1/eval30_val60_gpu7/predict.py"','predictor',str(model),str(BUNDLE/'box600-locked/bin/python')]
        with sp.Popen(cmd,env=env,stdin=sp.PIPE,stdout=sp.PIPE) as model_process:
            try:
                if read_exact(model_process.stdout,6,240)!=b'READY\n': raise RuntimeError('Box600 handshake failed')
                warmup(model_process, model)
                install_execution(server,contract=contract,predictor=model_process,seed=200002000,preview=workspace and not window,window=window)
                @asynccontextmanager
                async def lifespan(app):
                    async with server._lifespan(app):
                        cfg=server.client_state.config
                        from conf.robots_conf import RobotType
                        if cfg.language.task_id!=face or cfg.language.file_path!='box600-language.json' or cfg.language.auto_mode:
                            raise ValueError('OpenRAIL language configuration mismatch')
                        cfg.robots.type=RobotType.TIANJI
                        cfg.robots.tianji.camera_config=str(camera)
                        cfg.robots.tianji.observation_mode='whole_body'
                        cfg.robots.tianji.include_readonly_evidence=True
                        robot=cfg.robots.tianji
                        robot.enable_motion=bool(route or policy)
                        robot.async_reset=True
                        robot.motion_profiles=contract['motion_profiles']
                        robot.field_authority='both' if route and policy else 'reset' if route else 'policy' if policy else 'none'
                        if route: robot.reviewed_reset=route
                        print('TIANJI_AUTHORITY',robot.field_authority,flush=True)
                        cfg.visualize.host='127.0.0.1';cfg.visualize.port=8765 if workspace else 18765
                        cfg.vision.history_frame=False
                        cfg.record.switch=False
                        async def watch():
                            while master.poll() is None and model_process.poll() is None:
                                await asyncio.sleep(.1 if window else .25)
                                v=server.client_state.vla_client
                                if v and v.is_control_thread_running:
                                    if window:
                                        await controls.poll_window(v)
                                    elif not controls.connected():
                                        await asyncio.to_thread(v.stop_control)
                            controls.cancel.set()
                            web.should_exit=True
                        task=asyncio.create_task(watch())
                        try: yield
                        finally:
                            task.cancel()
                            if controls.busy:
                                controls.cancel.set()
                                if controls.task is not None:
                                    await controls.task
                server.app.router.lifespan_context=lifespan
                if reset_candidate is not None:
                    from robot_integration.information.openrail_workspace import CLEAR_PATH, install_workspace, workspace_page
                    install_workspace(server, controls, inference_enabled=workspace)
                    from fastapi.responses import HTMLResponse
                    page = workspace_page((server.STATIC_DIR/'index.html').read_text(), route)
                @server.app.middleware('http')
                async def restrict(req,call_next):
                    if reset_candidate is not None and req.method == 'GET' and req.url.path in ('/', '/static/index.html'):
                        return HTMLResponse(page, headers={'Cache-Control':'no-store'})
                    if req.method not in ('HEAD','GET'):
                        path=req.url.path
                        if path in ('/api/client/control/start','/api/client/control/reset') or (reset_candidate and path == CLEAR_PATH):
                            if req.headers.get('origin') not in (f'http://127.0.0.1:{port}',f'http://localhost:{port}'):
                                return JSONResponse({'detail':'仅允许本机正式页面'},403)
                        allowed={'/api/client/observe/start','/api/client/stop'}
                        v = server.client_state.vla_client
                        if window and path == '/api/client/stop':
                            controls.policy_epoch += 1
                        if window and v and v.is_control_thread_running:
                            if path not in ('/api/client/stop','/api/client/control/start'):
                                return JSONResponse({'detail':'先停止 Control'},409)
                            if path == '/api/client/stop' and req.method == 'POST':
                                await asyncio.to_thread(v.stop_control)
                        if controls.busy:
                            if req.method=='POST' and path in ('/api/client/stop','/api/client/pause'):
                                controls.cancel.set()
                                return JSONResponse({'status':'ok','message':'取消已请求，等待停稳和 END 确认'})
                            return JSONResponse({'detail':'Reset 正在运行'},409)
                        if master.poll() is None and model_process.poll() is None:
                            if not controls.fault:
                                allowed = allowed_actions(route, policy, workspace=workspace)
                            elif reset_candidate and controls.clear_id:
                                allowed.add(CLEAR_PATH)
                        if req.method!='POST' or path not in allowed:
                            return JSONResponse({'detail':'该操作未启用，请核对当前运行模式'},403)
                        if req.url.path.endswith('/observe/start') and server.client_state.vla_client is None:
                            if sp.check_output(['ss','-Htn','state','established','dport = :5761']).strip():
                                return JSONResponse({'detail':'已有 5761 观测会话，请先释放'},409)
                    if window and req.method == 'POST' and req.url.path == '/api/client/control/start':
                        v = server.client_state.vla_client
                        intent = req.headers.get('x-f5-intent')
                        if not v or req.headers.get('x-f5-route') != route['f5_route_id']:
                            return JSONResponse({'detail':'请从当前 F5 页面操作'},409)
                        if intent == 'stop':
                            controls.policy_epoch += 1
                            await asyncio.to_thread(v.stop_control)
                            controls.notice = 'Control 已停止并释放'
                            return JSONResponse({'status':'ok','message':controls.notice})
                        if intent != 'start' or v.is_control_thread_running or controls.start_pending:
                            return JSONResponse({'detail':'Control 状态已变化'},409)
                    return await call_next(req)
                web=uvicorn.Server(uvicorn.Config(server.app,host='127.0.0.1',port=port,access_log=False))
                web.run()
            finally:
                model_process.terminate()
                try: model_process.wait(timeout=10)
                except sp.TimeoutExpired: model_process.kill();model_process.wait()

def main():
    import argparse
    parser = argparse.ArgumentParser(description='F5 OpenRAIL，启动不发动作')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--check-reset', nargs='?', const='current', choices=('current',), help='离线核对固定轨迹')
    group.add_argument('--reset-only', nargs='?', const='current', choices=('current',), help='仅启用固定轨迹 Reset，启动不动，禁用策略')
    group.add_argument('--workspace', action='store_true', help='原生 OpenRAIL 9000：Observe、动态 Reset、只读 Infer')
    group.add_argument('--workspace-control', action='store_true', help='原生 Control：新鲜 F5 前十步，单块到位后释放')
    args = parser.parse_args()
    if args.check_reset:
        from .field_control import candidate_plan
        contract = field_contract((BUNDLE/'live-box600.MHbEW50V/robot.live.ini').read_bytes())
        candidate_plan(args.check_reset,contract,BUNDLE,CFG,INI_HASH)
        print('仅离线检查，未连接控制器、未审核、未下发')
    elif args.workspace or args.workspace_control:
        launch(workspace=True, window=args.workspace_control)
    else:
        launch(reset_candidate=args.reset_only)


if __name__=='__main__': main()

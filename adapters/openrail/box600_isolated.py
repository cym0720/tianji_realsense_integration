"""Production OpenRAIL factory, real F5 predictor, isolated virtual hardware only."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np
from .pi05_box600 import read_exact, ROLES, make_input, load_contract
from .box600_live_diagnostic import TIMING


def contract():
    return dict(camera=dict(source='isolated replay',mode='native_640x360'),
        joints=dict(source='virtual robot only',source_order=list(range(14)),signs=[1]*14,
                    zeros_rad=[0]*14,limits_rad=[[-4,4]]*14,jump_rad=[.5]*14),
        grippers={s:dict(source='virtual linear actuator',raw=[0,1000],meters=[0,.12]) for s in ('left','right')})


def sample():
    with np.load(os.environ['F5_REPLAY']) as data:
        return data['openrail_state'].copy(),data['rgb'].copy()


def event(tag, **kwargs):
    print(json.dumps(dict(event=tag,**kwargs)),flush=True)


def launch():
    import uvicorn
    from web_client import server
    from client.robots.robot_proxy import RobotProxy
    from client.core.visualize_server import VisualizeServer
    from .box600_handoff_web import install_execution
    from fastapi.responses import JSONResponse
    parser=argparse.ArgumentParser()
    parser.add_argument('--config',required=True,type=Path)
    parser.add_argument('--bundle',required=True,type=Path)
    parser.add_argument('--replay',required=True,type=Path)
    args=parser.parse_args()
    if args.config.resolve()!=server.ROOT/'conf'/'box600-f5-isolated.yaml':
        raise ValueError('isolated configuration only')
    os.environ['conf_file']=args.config.name
    os.environ['F5_REPLAY']=str(args.replay.resolve(strict=True))
    root=args.bundle.resolve()
    model=Path((root/'checked-model-path').read_text().strip())
    state,rgb=sample()
    obs={'obs.state':state, **{'cam.'+s:rgb[i] for i,s in enumerate(ROLES)}}
    state,rgb=make_input(obs,load_contract(contract()))
    def isolated_proxy(robot_type, config):
        if robot_type.value!='tianji': raise ValueError('expected Tianji')
        return RobotProxy('tianji',config,robot_module='adapters.openrail.box600_virtual_robot')
    server._create_robot=isolated_proxy
    VisualizeServer.kill_port=lambda *_:None
    @server.app.middleware('http')
    async def isolate(request, call_next):
        if request.method not in ('GET','HEAD') and request.url.path not in {
                '/api/client/observe/start','/api/client/infer/start','/api/client/control/start'}:
            return JSONResponse({'detail':'isolated test'},status_code=403)
        result=await call_next(request)
        if request.method=='POST': event(request.url.path,status=result.status_code)
        return result
    cmd=['bash','-c','source "$1/setup.sh" && exec "$2" -Bu "$1/eval30_val60_gpu7/predict.py"',
         'predictor',str(model),str(root/'box600-locked/bin/python')]
    env={k:v for k,v in os.environ.items() if k not in ('PYTHONPATH','VIRTUAL_ENV','SSHPASS','FIELD_SSH_PASSWORD')}
    with subprocess.Popen(cmd,env=env,stdin=subprocess.PIPE,stdout=subprocess.PIPE) as predictor:
        try:
            if read_exact(predictor.stdout,6,240)!=b'READY\n':raise RuntimeError('F5 handshake failed')
            predictor.stdin.write(b'F5 200002000\n'+state.tobytes()+rgb.tobytes())
            predictor.stdin.flush()
            read_exact(predictor.stdout,3200,120)  # discard cold JIT; never publish it
            install_execution(server,contract=contract(),predictor=predictor,seed=200002000)
            event('F5_READY',pid=predictor.pid)
            uvicorn.run(server.app,host='127.0.0.2',port=19081,access_log=False)
        finally:
            predictor.terminate()
            try: predictor.wait(timeout=8)
            except subprocess.TimeoutExpired: predictor.kill();predictor.wait()

if __name__=='__main__': launch()

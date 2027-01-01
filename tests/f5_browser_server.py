"""Isolated OpenRAIL HTTP and WebSocket UI with the same Proxy as the rolling probe."""
import asyncio
from contextlib import asynccontextmanager
import sys
import tempfile
import json
from pathlib import Path

import uvicorn
from fastapi.responses import HTMLResponse, PlainTextResponse, Response
from robot_integration.information.openrail_workspace import install_workspace, workspace_page
from robot_integration.motion.f5_reset import CURRENT_ID


async def exercise(server, controls, cfg):
    temp = tempfile.TemporaryDirectory()
    first = Path(temp.name)/'first.json'
    if cfg.robots.tianji.get('test_control_error'):
        del cfg.robots.tianji.test_control_error
        cfg.robots.tianji.test_control_error = str(first)
    app = server.app
    field = server.client_state
    install_workspace(server, controls, inference_enabled=True)
    page = workspace_page((server.STATIC_DIR/'index.html').read_text(), {'f5_route_id':CURRENT_ID})
    @asynccontextmanager
    async def lifespan(app):
        async with server._lifespan(app):
            field.config = cfg
            yield
    app.router.lifespan_context = lifespan
    @app.middleware('http')
    async def isolate(req, call_next):
        path = req.url.path
        if req.method == 'POST': print('POST',path,flush=True)
        if path == '/offline-only': return PlainTextResponse('isolated-tianji')
        if path == '/': return HTMLResponse(page)
        if path == '/static/constants.js':
            return Response((server.STATIC_DIR/'constants.js').read_text().replace(':8765`',':18765`'),media_type='application/javascript')
        if req.method != 'GET' and path not in {'/api/client/'+k+'/start' for k in ('observe','infer','control')}:
            return Response(status_code=403)
        return await call_next(req)
    web = uvicorn.Server(uvicorn.Config(app,host='127.0.0.1',port=19147,access_log=False))
    serving = asyncio.create_task(web.serve())
    try:
        while not web.started:
            if serving.done(): raise RuntimeError('isolated server failed')
            await asyncio.sleep(.05)
        args = ['--fault'] if cfg.robots.tianji.get('test_control_error') else []
        proc = await asyncio.create_subprocess_exec(sys.executable,str(Path(__file__).with_name('f5_browser_check.py')),*args)
        assert await proc.wait()==0
        history = await asyncio.to_thread(field.vla_client.robot.history)
        if args:
            previous = json.loads(first.read_text())
            for events in (previous, history):
                assert events[0]=='BEGIN' and events[-1]=='END' and len(events)>8
            history = previous + history
        count = 2 if args else 1
        print('HISTORY',len(history),[(i,x) for i,x in enumerate(history) if isinstance(x,str)][:16])
        assert history.count('BEGIN')==history.count('END')==count and history[-1]=='END'
        print('RESULT browser',count,'sessions',sum(isinstance(x,list) for x in history),'targets')
    finally:
        web.should_exit=True
        await serving
        temp.cleanup()

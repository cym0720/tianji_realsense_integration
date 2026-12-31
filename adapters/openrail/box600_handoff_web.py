"""Start the formal OpenRAIL web UI idle, with only Observe enabled for handoff."""
from contextlib import asynccontextmanager
import os
from pathlib import Path


def main():
    import uvicorn
    from fastapi.responses import FileResponse, JSONResponse
    from conf.robots_conf import RobotType
    from web_client import server
    from client.core.visualize_server import VisualizeServer

    @asynccontextmanager
    async def lifespan(app):
        async with server._lifespan(app):
            cfg = server.client_state.config
            cfg.robots.type = RobotType.TIANJI
            cfg.robots.tianji.observation_mode = 'whole_body'
            cfg.robots.tianji.camera_config = os.environ['TIANJI_FIELD_CAMERAS']
            cfg.robots.tianji.enable_motion = False
            cfg.record.switch = False
            cfg.visualize.host = '127.0.0.1'
            cfg.visualize.port = 8765
            VisualizeServer.kill_port = lambda *_: None
            yield  # The operator, not startup, chooses when to Observe.

    server.app.router.lifespan_context = lifespan

    @server.app.middleware('http')
    async def observe_only(request, call_next):
        writes_observe = request.method == 'POST' and request.url.path == '/api/client/observe/start'
        if request.method not in ('GET', 'HEAD') and not writes_observe:
            return JSONResponse({'detail': 'Observe only: Infer, Reset and Control disabled'}, status_code=403)
        return await call_next(request)

    @server.app.get('/box600/reset-preview', include_in_schema=False)
    async def reset_preview():
        return FileResponse(Path(os.environ['TIANJI_RESET_PREVIEW']), media_type='text/html')

    uvicorn.run(server.app, host='127.0.0.1', port=9000, access_log=False)


if __name__ == '__main__':
    main()

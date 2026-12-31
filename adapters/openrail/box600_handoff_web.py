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
        config = server._config_path(os.environ['conf_file'])
        camera = Path(os.environ['TIANJI_FIELD_CAMERAS'])
        if not config.is_file() or not camera.is_file():
            raise RuntimeError('OpenRAIL Setup YAML and field camera YAML must both exist')
        async with server._lifespan(app):
            cfg = server.client_state.config
            server._apply_yaml_config(cfg, config)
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
    original_toggle = server._bg_toggle_observe_and_broadcast
    toggle_lock = server.asyncio.Lock()

    async def toggle_and_release():
        # Stock Observe Stop pauses the worker but leaves devices opened.
        async with toggle_lock:
            client = server.client_state.vla_client
            if client is not None:
                await server.asyncio.to_thread(server._cleanup)
                await server._broadcast_to_web({'type': 'status', 'data': {
                    'running': False, 'paused': False, 'observe_running': False,
                    'inference_running': False, 'control_running': False,
                    'message': 'Observe stopped; session closed.',
                }})
                return
            await original_toggle()

    server._bg_toggle_observe_and_broadcast = toggle_and_release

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

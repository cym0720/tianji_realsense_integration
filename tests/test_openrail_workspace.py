"""OpenRAIL F5 workspace uses native Observe and Infer but never policy motion."""
import asyncio
import threading
from types import SimpleNamespace as NS

from robot_integration.information.openrail_workspace import field_status, workspace_page
from robot_integration.motion.f5_reset import CURRENT_ID
from adapters.openrail.box600_field import allowed_actions


def status(**changes):
    args = dict(observing=True, inferring=False, controlling=False, pages=1, busy=False,
                fault=None, changing=False, inference_enabled=True)
    return field_status(**{**args, **changes})


def test_observe_reset_infer_exclusive():
    assert status()['can_reset'] and status()['can_infer']
    assert 'Observe' in status(observing=False)['reason']
    assert status(inferring=True)['can_infer']
    assert status(inferring=True, controlling=True)['can_infer']
    combined = status(inferring=True, pages=2)['reason']
    assert 'Infer' in combined and '2 个页面' in combined
    assert not status(inference_enabled=False)['can_infer']
    for changes in [dict(observing=False), dict(pages=0), dict(pages=2), dict(busy=True),
                    dict(inferring=True), dict(controlling=True), dict(fault='END'), dict(changing=True)]:
        s = status(**changes)
        assert not s['can_reset'] and s['reason']
    assert not status(busy=True)['can_infer']
    actions = allowed_actions({'f5_route_id':CURRENT_ID}, False, workspace=True)
    assert actions == {'/api/client/observe/start','/api/client/infer/start',
                       '/api/client/control/reset','/api/client/stop'}


def test_bind_native_workspace():
    html = '<body><button id="btn-reset"></button><div class="section-title">Key Statistics</div></body>'
    page = workspace_page(html, {'f5_route_id': CURRENT_ID})
    assert page.count('id="btn-reset"') == 1 and CURRENT_ID in page
    assert 'event.isTrusted' in page and 'tianji-status' in page
    assert '/api/client/control/start' not in page


def test_toggle_already_queued_cannot_run_during_reset():
    from robot_integration.information.openrail_workspace import install_workspace
    calls = []
    async def toggle(*args): calls.append('toggle')
    state = NS(ws_lock=threading.Lock(),ws_clients={1},vla_client=None,stopping=False)
    server = NS(client_state=state, _collect_stats=lambda: dict(observe_running=True),
                _bg_toggle_observe_and_broadcast=toggle, _bg_toggle_infer_and_broadcast=toggle,
                reset_resume_lock=asyncio.Lock())
    controls = NS(busy=True,fault=None,notice='')
    install_workspace(server, controls, inference_enabled=True)
    asyncio.run(server._bg_toggle_infer_and_broadcast(None))
    assert not calls and not server._collect_stats()['tianji']['can_reset']
    controls.busy=False
    asyncio.run(server._bg_toggle_observe_and_broadcast())
    assert calls == ['toggle'] and server._collect_stats()['tianji']['can_reset']

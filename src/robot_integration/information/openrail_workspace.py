"""Native OpenRAIL monitor extension for the fixed F5 route; no extra HTTP API."""
from pathlib import Path

from robot_integration.motion.f5_reset import CURRENT_ID


def preview_stats(checks, request_ms, timestamp):
    """A diagnostic reply contains no action array and cannot be fitted or sent."""
    return dict(ref=timestamp, request_ms=round(request_ms, 1),
                limits=len(checks['joint_limit_violations']),
                jumps=len(checks['execution_jump_flags']),
                grippers=len(checks['gripper_uncalibrated_targets']))


def field_status(*, observing, inferring, controlling, pages, busy, fault, changing, inference_enabled) -> dict:
    reason = ''
    if fault:
        reason = '故障：' + str(fault)
    elif busy:
        reason = '正在回位，点 Stop 取消'
    elif changing:
        reason = '正在切换，请稍候'
    elif controlling:
        reason = '控制中，请先 Stop'
    elif not observing:
        reason = '请先点 Observe 启动观测'
    elif inferring:
        reason = '只读推理中，先点 Infer 停止推理再回位'
    elif pages != 1:
        reason = '请只保留一个已连接的操作页面'
    return dict(can_reset=not reason, reason=reason, busy=busy, changing=changing,
                can_infer=bool(inference_enabled and observing and not (busy or changing or controlling or fault)),
                inference_enabled=inference_enabled)


def install_workspace(server, controls, *, inference_enabled):
    """Use the same stats for the native WebSocket and GET /api/client/status."""
    collect = server._collect_stats
    state = server.client_state
    controls.changing = False
    controls.toggle_error = ''

    def stats():
        data = collect()
        with state.ws_lock:
            pages = len(state.ws_clients)
        info = field_status(observing=bool(data.get('observe_running')),
                            inferring=bool(data.get('inference_running')),
                            controlling=bool(data.get('control_running')), pages=pages,
                            busy=controls.busy, fault=controls.fault,
                            changing=controls.changing or state.stopping,
                            inference_enabled=inference_enabled)
        binding = getattr(state.vla_client, '_box600_binding', {})
        if binding.get('fault'):
            info['can_infer'] = False
        info['preview'] = binding.get('preview')
        info['notice'] = controls.toggle_error or controls.notice
        data['tianji'] = info
        return data

    def guard(toggle):
        async def guarded(*args):
            # Native POST schedules a task. Check again when that task actually runs.
            if controls.busy or controls.changing or state.stopping or server.reset_resume_lock.locked():
                return
            controls.changing = True
            controls.toggle_error = controls.notice = ''
            try:
                await toggle(*args)
            finally:
                controls.changing = False
        return guarded

    server._collect_stats = stats
    server._bg_toggle_observe_and_broadcast = guard(server._bg_toggle_observe_and_broadcast)
    server._bg_toggle_infer_and_broadcast = guard(server._bg_toggle_infer_and_broadcast)
    # The native background Observe task logs creation failures but does not send them to the UI.
    create = getattr(server, '_ensure_vla_client_created', None)
    if create is not None:
        def create_or_report():
            try:
                return create()
            except Exception as exc:
                controls.toggle_error = 'Observe 启动失败：' + str(exc)
                raise
        server._ensure_vla_client_created = create_or_report


def workspace_page(html, route):
    marker = '<div class="section-title">Key Statistics</div>'
    if (route['f5_route_id'] != CURRENT_ID or html.count('id="btn-reset"') != 1
            or marker not in html or '</body>' not in html):
        raise ValueError('F5 Reset 页面与轨迹不匹配')
    bar = ('<div id="tianji-status" role="status" style="font-size:13px;line-height:1.5;'
           'padding:4px 0;overflow-wrap:anywhere">天机 F5 · 正在连接 OpenRAIL…</div>')
    script = Path(__file__).with_suffix('.js').read_text(encoding='utf-8').replace('ROUTE_ID', CURRENT_ID)
    return (html.replace(marker, bar + marker, 1).replace('Reset robot</dd>', '固定回位仅限按钮</dd>')
            .replace('</body>', '<script>' + script + '</script></body>'))

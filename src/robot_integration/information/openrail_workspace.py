"""Native OpenRAIL monitor extension for Tianji Reset; one acknowledgement-only recovery endpoint."""
import asyncio
import time
from pathlib import Path
from robot_integration.motion.reset_feedback import start_reason

from robot_integration.motion.f5_reset import CURRENT_ID


def preview_stats(checks, request_ms, timestamp):
    """A diagnostic reply contains no action array and cannot be fitted or sent."""
    return dict(ref=timestamp, request_ms=round(request_ms, 1),
                limits=len(checks['joint_limit_violations']),
                jumps=sum(row < checks['execution_steps'] for row, _ in checks['joint_jump_flags']),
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
    else:
        reasons = []
        if inferring:
            reasons.append('先点 Infer 停止推理')
        if pages != 1:
            reasons.append(f'已连接 {pages} 个页面，请只保留一个操作页')
        reason = '；'.join(reasons)
    return dict(can_reset=not reason, reason=reason, busy=busy, changing=changing,
                can_infer=bool(inference_enabled and observing and not (busy or changing or fault)),
                inference_enabled=inference_enabled)


CLEAR_PATH = '/api/client/reset-fault/clear'


async def clear_fault(server, controls, fault_id):
    from fastapi import HTTPException
    state = server.client_state
    if (not fault_id or fault_id != controls.clear_id or not controls.fault or controls.busy
            or controls.changing or server.reset_resume_lock.locked()):
        raise HTTPException(409, '无匹配故障或当前操作未结束')
    v, robot = server._require_runtime('clear_reset_fault')
    if (not state.running or state.stopping or not v.is_observe_thread_running
            or v.is_control_thread_running or v.is_inference_thread_running or not controls.claim_page()):
        raise HTTPException(409, '需单一操作页面，仅开启 Observe')
    async with server.reset_resume_lock:
        controls.changing = True
        try:
            result = await asyncio.to_thread(robot.clear_reset_fault, fault_id)
            if result.get('cleared') != fault_id or robot is not state.robot:
                raise RuntimeError('清除回执不匹配')
            controls.clear_id = controls.fault = None
            controls.notice = '已清除上位机回位故障，未发运动指令'
            print(controls.notice, result['frames'], flush=True)
            return {'status':'ok', 'frames': result['frames']}
        except Exception as exc:
            controls.notice = '未清除：' + str(exc)
            raise HTTPException(409, controls.notice) from exc
        finally:
            controls.changing = False


def install_workspace(server, controls, *, inference_enabled):
    """Use the same stats for the native WebSocket and GET /api/client/status."""
    collect = server._collect_stats
    state = server.client_state
    controls.changing = False
    controls.toggle_error = ''

    if hasattr(server, 'app'):
        from fastapi import Request, HTTPException

        @server.app.post(CLEAR_PATH)
        async def acknowledge(request: Request):
            if request.headers.get('origin') not in (f'http://127.0.0.1:{request.url.port}',
                                                    f'http://localhost:{request.url.port}'):
                raise HTTPException(403, '仅允许本机正式页面')
            return await clear_fault(server, controls, request.headers.get('x-reset-fault'))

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
        info['clear_id'] = getattr(controls, 'clear_id', None) if controls.fault else None
        info['can_clear'] = bool(info['clear_id'] and pages == 1 and data.get('observe_running')
                                 and not (info['busy'] or info['changing'] or data.get('inference_running')
                                          or data.get('control_running')))
        if info['can_reset'] and inference_enabled and binding and getattr(controls, 'route', None):
            sample = binding.get('reset_sample')
            reason = '等待新观测核对回位起点'
            if sample and 0 <= time.monotonic_ns()-sample[0] <= 500_000_000:
                reason = start_reason(sample[1], controls.route)
            if reason:
                info.update(can_reset=False, reason=reason)
        if binding.get('fault'):
            info['can_infer'] = False
        info['policy_enabled'] = bool(getattr(controls, 'policy', False))
        info['preview'] = binding.get('preview')
        info['notice'] = controls.toggle_error or controls.notice
        if controls.fault and controls.notice.endswith(str(controls.fault)):
            info['notice'] = controls.toggle_error
        if binding.get('worker_error'):
            info.update(policy_enabled=False, can_reset=False,
                        notice='控制进程已停止，请停止再启动 Observe：' + binding['worker_error'])
        if binding.get('fault'):
            info.update(policy_enabled=False, notice=binding['fault'])
        data['tianji'] = info
        return data

    def guard(toggle, *, infer=False):
        async def guarded(*args):
            # Native POST schedules a task. Check again when that task actually runs.
            if (infer and controls.fault) or controls.busy or controls.changing or state.stopping or server.reset_resume_lock.locked():
                return
            controls.changing = True
            controls.toggle_error = controls.notice = ''
            try:
                client = state.vla_client
                await toggle(*args)
                # Observe Stop normally retains the worker. Retire a failed
                # worker only after operator stop and a confirmed release.
                binding = getattr(client, '_box600_binding', {})
                if (not infer and binding.get('worker_error') and not binding.get('fault')
                        and state.vla_client is client and not client.is_observe_thread_running
                        and not client.is_control_thread_running and not client.is_inference_thread_running):
                    async with server.reset_resume_lock:
                        await asyncio.to_thread(server._cleanup)
            finally:
                controls.changing = False
        return guarded

    server._collect_stats = stats
    server._bg_toggle_observe_and_broadcast = guard(server._bg_toggle_observe_and_broadcast)
    server._bg_toggle_infer_and_broadcast = guard(server._bg_toggle_infer_and_broadcast, infer=True)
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
    if route.get('planner'):
        from robot_integration.motion.dynamic_reset import verify
        verify(route)
        identity = route['f5_route_id']
    else:
        identity = CURRENT_ID
    if (route['f5_route_id'] != identity or html.count('id="btn-reset"') != 1
            or marker not in html or '</body>' not in html):
        raise ValueError('F5 Reset 页面与轨迹不匹配')
    bar = ('<div id="tianji-status" role="status" style="font-size:13px;line-height:1.5;'
           'padding:4px 0;overflow-wrap:anywhere">天机 F5 · 正在连接 OpenRAIL…</div>')
    bar += ('<button type="button" id="btn-clear-reset" hidden disabled '
            'style="margin:4px 0 10px;padding:6px 10px">清除回位故障（不运动）</button>')
    script = Path(__file__).with_suffix('.js').read_text(encoding='utf-8').replace('ROUTE_ID', identity)
    script = script.replace('RESET_KIND', '从实姿动态规划' if route.get('planner') else '固定快照回放')
    return (html.replace(marker, bar + marker, 1).replace('Reset robot</dd>', '回位仅限按钮</dd>')
            .replace('</body>', '<script>' + script + '</script></body>'))

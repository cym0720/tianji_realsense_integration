"""Pace an unchanged dual-arm path from feedback. No command transport here."""
import logging
import time
from uuid import uuid4

import numpy as np


SIDES = ('left', 'right')
LIMIT = .01  # rad, applies separately to last accepted and prospective setpoints


class TrackingFault(RuntimeError):
    pass


class StartMismatch(ValueError):
    pass


def serials(snap):
    return tuple(snap.arms[side].frame_serial for side in SIDES)


def advanced(now, previous):
    return all(0 < (a-b) % 1_000_000 < 500_000 for a,b in zip(now, previous))


def axis(i):
    return ('左' if i < 7 else '右') + f'J{i%7+1}'


def start_reason(q, preset):
    if preset.get('planner'):
        q = np.asarray(q)
        if q.shape != (14,) or not np.isfinite(q).all() or np.any(q < preset['lower_rad']) or np.any(q > preset['upper_rad']):
            return '当前反馈无效或超出实装关节限位'
        return ''
    delta = np.abs(np.asarray(q) - preset['start_rad'])
    if np.any(delta > preset['start_tolerance_rad']):
        i = int(delta.argmax())
        return f'不在固定轨迹起点，{axis(i)} 偏差 {np.degrees(delta[i]):.3f}°，未下发'
    return ''


def verify_open(snapshot):
    for side in ('left', 'right'):
        if (not snapshot.gripper_is_usable(side, 300_000_000) or
                snapshot.grippers[side].position_raw != 1000):
            raise RuntimeError(f'{side} 夹爪非已验证全开状态，Reset 不写夹爪')


def wait_point(snapshot, positions, previous, target, index, last_seq, generation,
               *, field, cancelled, clock, interval):
    """Do not write while waiting; never give a previous-target violation grace."""
    start = clock.monotonic()
    deadline = start + 2 * interval
    while True:
        if cancelled():
            return None
        snap = snapshot()
        if snap.connection_generation != generation:
            raise RuntimeError('feedback connection changed during Reset')
        if field:
            verify_open(snap)
        q = positions(snap)
        seq = serials(snap)
        fresh = advanced(seq, last_seq)
        tracking = np.abs(q-previous)
        distance = np.abs(q-target)
        now = clock.monotonic()
        if cancelled():
            return None
        if tracking.max() > LIMIT:
            why, i = '已发点跟踪超差', int(tracking.argmax())
        elif now >= deadline:
            why = '待发点距离未收敛' if fresh else '双臂反馈未推进或等待超时'
            i = int(distance.argmax())
        elif fresh and distance.max() <= LIMIT:
            return seq
        else:
            # A repeated frame cannot demonstrate convergence during a hold.
            if fresh:
                last_seq = seq
            clock.sleep(min(.005, deadline-now))
            continue
        arm = snap.arms[SIDES[i//7]]
        age = 'n/a'
        if hasattr(snap, 'host_receive_ns'):
            age = f'{(clock.monotonic_ns()-snap.host_receive_ns)/1e6:.1f}ms'
        raise TrackingFault(
            f'Reset 第{index}点 {axis(i)} {why} (rad): actual={q[i]:.6f} '
            f'last={previous[i]:.6f} next={target[i]:.6f} '
            f'跟踪差={tracking[i]:.6f} 待发差={distance[i]:.6f} '
            f'速度={arm.velocities_rad_s[i%7]:.5f}rad/s 帧={seq} '
            f'接收后={age} 等待={(now-start)*1000:.1f}ms')


def fault_result(exc, released):
    result = {'error': str(exc)}
    if (isinstance(exc, TrackingFault) and released) or isinstance(exc, StartMismatch):
        result['clear_id'] = uuid4().hex
    return result


def confirm_clear(job, fault_id, clock=None):
    """Acknowledge only this worker's known, ended fault. Never send END or BEGIN."""
    clock = time if clock is None else clock
    if not fault_id or not job or job.thread.is_alive() or job.result.get('clear_id') != fault_id:
        raise RuntimeError('没有匹配的可清除回位故障')
    motion = job.motion
    with motion._lock:
        if motion._client is not None or motion._failure is not None:
            raise RuntimeError('运动会话未释放或结果未知')
        seq = generation = None
        count = 0
        deadline = clock.monotonic()+.6
        while clock.monotonic() < deadline:
            snap = job.snapshot()  # same worker's fresh/error-checked reader
            if seq is None:
                generation = snap.connection_generation
            if snap.connection_generation != generation:
                raise RuntimeError('复核时反馈连接变化')
            for side in SIDES:
                arm = snap.arms[side]
                if arm.error_code or arm.mode not in (0,1):
                    raise RuntimeError(f'{side} 控制器状态异常或拖拽中')
                if not all(abs(v) <= .005 for v in arm.velocities_rad_s):
                    raise RuntimeError('双臂未停稳')
            current = serials(snap)
            if seq is None or advanced(current,seq):
                count += 1
                seq = current
                if count == 3:
                    logging.getLogger(__name__).info('Reset clear verified: %s frames=%s',job.result['error'],seq)
                    return {'cleared':fault_id, 'frames':seq}
            clock.sleep(.02)
        raise TimeoutError('复核未取得双臂连续新反馈')

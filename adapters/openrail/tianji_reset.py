"""Generic, arm-only Tianji Reset. Presets are supplied by the deployment,
not the browser; no fallback to the base class's manual per-point actions.
"""
import math
import time

import numpy as np

from robot_integration.motion.interpolation import smoothstep_interpolate


def vector(values):
    q = np.asarray(values)
    if q.shape != (14,) or q.dtype.kind not in 'fiu' or not np.isfinite(q).all():
        raise ValueError('expected 14 finite arm positions in radians')
    return q.astype(float)


def positions(snapshot, field='positions_rad'):
    return vector([x for side in ('left', 'right') for x in getattr(snapshot.arms[side], field)])


def route(preset, current, motion):
    if not preset:
        raise ValueError('Reset 未配置：缺少已审核的双臂目标及路径')
    for key in ('mapping_source', 'limits_source', 'route_source'):
        if not isinstance(preset.get(key), str) or not preset[key].strip():
            raise ValueError(f'Reset 缺少审核依据: {key}')
    lo, hi = vector(preset['lower_rad']), vector(preset['upper_rad'])
    start = vector(preset['start_rad'])
    tolerance = vector(preset['start_tolerance_rad'])
    if np.any(tolerance < 0) or np.any(np.abs(current-start) > tolerance):
        raise ValueError('Reset 当前姿态偏离已审核路径起点')
    waypoints = preset['waypoints_rad']
    if not isinstance(waypoints, (list, tuple)) or len(waypoints) > 16:
        raise ValueError('invalid reviewed waypoints')
    points = [current, *map(vector, waypoints), vector(preset['target_rad'])]
    if np.any(lo >= hi) or np.any(np.stack(points) < lo) or np.any(np.stack(points) > hi):
        raise ValueError('Reset 超出实装限位')
    durations = preset['durations_s']
    if len(durations) != len(points)-1 or any(not math.isfinite(t) or t <= 0 for t in durations):
        raise ValueError('invalid reviewed segment timing')
    if sum(durations) > 10:
        raise ValueError('Reset 超出当前同步 RPC 执行预算，禁止截短或加速')
    segments = []
    for a, b, duration in zip(points, points[1:], durations):
        ts, qs = smoothstep_interpolate(a, b, duration, 20)
        if np.min(np.diff(ts)) < motion._MIN_SEND_INTERVAL_S or np.max(np.abs(np.diff(qs, axis=0))) > motion._MAX_SPEED_RAD_S * motion._MIN_SEND_INTERVAL_S * .79:
            raise ValueError('Reset 路径采样超出控制服务速率限制')
        segments.append((ts, qs))
    return segments


def reset_arms(motion, snapshot, preset):
    with motion._lock:
        if not motion._enabled or motion._client is not None or motion._failure is not None:
            raise RuntimeError('Reset denied: read-only, active or faulted motion session')
        first = snapshot()
        start = positions(first)
        segments = route(preset, start, motion)
        generation = first.connection_generation
        try:
            motion.send(start)
            for ts, qs in segments:
                for interval, q in zip(np.diff(ts), qs[1:]):
                    time.sleep(float(interval))  # no burst to catch up after a delay
                    snap = snapshot()
                    if snap.connection_generation != generation:
                        raise RuntimeError('feedback connection changed during Reset')
                    if np.max(np.abs(positions(snap)-q)) > .01:
                        raise RuntimeError('Reset tracking error')
                    motion.send(q)
                    if not np.allclose(motion._last_target, q, atol=1e-9, rtol=0):
                        raise RuntimeError('Reset was rate limited')
            final = snapshot()
        finally:
            if motion._client is not None:
                motion.finish()
        # END is not arrival. Require consecutive *new* feedback from both arms.
        last = [final.arms[s].frame_serial for s in ('left', 'right')]
        deadline = time.monotonic()+1.
        stable = 0
        while time.monotonic() < deadline:
            time.sleep(.02)
            snap = snapshot()
            if snap.connection_generation != generation:
                raise RuntimeError('feedback connection changed after Reset')
            seq = [snap.arms[s].frame_serial for s in ('left', 'right')]
            if not all(0 < (new-old) % 1_000_000 < 500_000 for new, old in zip(seq, last)):
                continue
            last = seq
            settled = (np.max(np.abs(positions(snap)-segments[-1][1][-1])) <= .002 and
                       np.max(np.abs(positions(snap, 'velocities_rad_s'))) <= .005)
            stable = stable+1 if settled else 0
            if stable >= 3:
                return {'arrived': True, 'frame_serial': seq, 'positions_rad': positions(snap).tolist()}
        raise TimeoutError('Reset 未取得双臂新反馈到位证据')

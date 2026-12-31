"""Generic, arm-only Tianji Reset. Presets are supplied by the deployment,
not the browser; no fallback to the base class's manual per-point actions.
"""
import math
import time

import numpy as np

from .motion import PreTargetReleased
from robot_integration.motion.interpolation import smoothstep_interpolate
from robot_integration.motion.f5_reset import check_start, verify_fixed_plan
from robot_integration.motion.reset_feedback import StartMismatch, advanced, serials, wait_point
from robot_integration.motion.dynamic_reset import plan, vector, check_anchor, check_stationary, position_anchor


def positions(snapshot, field='positions_rad'):
    return vector([x for side in ('left', 'right') for x in getattr(snapshot.arms[side], field)])


def route(preset, current, motion, *, asynchronous=False):
    if not preset:
        raise ValueError('Reset 未配置：缺少已审核的双臂目标及路径')
    if 'f5_route_id' in preset:
        verify_fixed_plan(preset)
    else:
        for key in ('mapping_source', 'limits_source', 'route_source'):
            if not isinstance(preset.get(key), str) or not preset[key].strip():
                raise ValueError(f'Reset 缺少审核依据: {key}')
    lo, hi = vector(preset['lower_rad']), vector(preset['upper_rad'])
    start = vector(preset['start_rad'])
    tolerance = vector(preset['start_tolerance_rad'])
    if np.any(tolerance < 0) or np.any(np.abs(current-start) > tolerance):
        raise ValueError('Reset 当前姿态偏离路径起点')
    waypoints = preset['waypoints_rad']
    if not isinstance(waypoints, (list, tuple)) or len(waypoints) > 16:
        raise ValueError('invalid reviewed waypoints')
    points = [current, *map(vector, waypoints), vector(preset['target_rad'])]
    if np.any(lo >= hi) or np.any(np.stack(points) < lo) or np.any(np.stack(points) > hi):
        raise ValueError('Reset 超出实装限位')
    durations = preset['durations_s']
    if len(durations) != len(points)-1 or any(not math.isfinite(t) or t <= 0 for t in durations):
        raise ValueError('invalid reviewed segment timing')
    if sum(durations) > (3600 if asynchronous else 10):
        raise ValueError('Reset 超出当前同步 RPC 执行预算，禁止截短或加速')
    speed,accel=motion.bounds['reset']
    segments = []
    for a, b, duration in zip(points, points[1:], durations):
        ts, qs = smoothstep_interpolate(a, b, duration, 20)
        dist=np.max(np.abs(b-a))
        if (np.min(np.diff(ts)) < motion._MIN_SEND_INTERVAL_S or
                1.5*dist/duration > speed or 6*dist/duration**2 > accel):
            raise ValueError('Reset 路径采样超出控制服务速率限制')
        segments.append((ts, qs))
    return segments


def reset_arms(motion, snapshot, preset, job=None):
    with motion._lock:
        if not motion._enabled or motion._client is not None or motion._failure is not None:
            raise RuntimeError('Reset denied: read-only, active or faulted motion session')
        field = preset and preset.get('f5_route_id')
        dynamic = preset and preset.get('planner')
        if dynamic:
            if job is None or motion._MIN_SEND_INTERVAL_S > .05:
                raise ValueError('动态回位需要异步监控及 20 Hz 下发支持')
            try:
                first = check_stationary(snapshot, positions, job.cancelled, time)
                start = positions(first)
                segments = plan(preset, start, motion.bounds['reset'], job.cancelled)
                # No 5762 connection while solving. Confirm new feedback before BEGIN.
                fresh = check_stationary(snapshot, positions, job.cancelled, time)
                check_anchor(first, fresh, positions, job.cancelled)
                def guard(read):
                    return position_anchor(first, read, positions, job.cancelled, time)
                if not segments:
                    if np.max(abs(positions(fresh)-preset['target_rad'])) > .002:
                        raise StartMismatch('到位复核未通过')
                    return dict(arrived=True,started=False,frame_serial=serials(fresh),
                                positions_rad=positions(fresh).tolist())
            except InterruptedError:
                return dict(cancelled=True,started=False)
        elif field:
            if job is None:
                raise ValueError('F5 requires a monitored Reset job')
            first = check_start(snapshot, preset, positions, job.cancelled, time)
        else:
            first = snapshot()
        if not dynamic:
            start = positions(first)
            segments = route(preset, start, motion, asynchronous=job is not None)
        if job:
            job.total = sum(len(ts)-1 for ts,_ in segments)
            if job.cancelled(): return dict(cancelled=True, started=False)
        generation = first.connection_generation
        try:
            if dynamic:
                try:
                    motion.send(start,profile='reset', start_guard=guard)
                except PreTargetReleased as exc:
                    job.released = True
                    if isinstance(exc.__cause__, InterruptedError) and job.cancelled():
                        return dict(cancelled=True, started=False, stopped=True)
                    raise
                except InterruptedError:
                    if motion._failure is not None: raise
                    return dict(cancelled=True,started=False)
            else:
                motion.send(start,profile='reset')
            index = 0
            cancelled = job.cancelled if job else lambda: False
            for ts, qs in segments:
                for interval, q in zip(np.diff(ts), qs[1:]):
                    if job and job.cancelled(): break
                    anchor = snapshot()  # only frames advancing after this ACK count
                    if anchor.connection_generation != generation:
                        raise RuntimeError('feedback connection changed during Reset')
                    seq = serials(anchor)
                    time.sleep(float(interval))  # no burst to catch up after a delay
                    if job and job.cancelled(): break
                    index += 1
                    seq = wait_point(snapshot, positions, motion._last_target, q, index, seq, generation,
                                     field=field, cancelled=cancelled, clock=time, interval=interval)
                    if seq is None or cancelled(): break
                    motion.send(q,profile='reset',planned_dt=float(interval))
                    if job: job.done += 1
                    if not np.allclose(motion._last_target, q, atol=1e-9, rtol=0):
                        raise RuntimeError('Reset was rate limited')
                if job and job.cancelled(): break
            final = snapshot()
        finally:
            if motion._client is not None:
                motion.finish()
                if job: job.released = True
        # END is not arrival. Require consecutive *new* feedback from both arms.
        last = serials(final)
        deadline = time.monotonic()+1.
        stable = 0
        while time.monotonic() < deadline:
            time.sleep(.02)
            snap = snapshot()
            if snap.connection_generation != generation:
                raise RuntimeError('feedback connection changed after Reset')
            seq = serials(snap)
            if not advanced(seq, last):
                continue
            last = seq
            cancelled = bool(job and job.cancelled())
            settled = ((cancelled or np.max(np.abs(positions(snap)-segments[-1][1][-1])) <= .002) and
                       np.max(np.abs(positions(snap, 'velocities_rad_s'))) <= .005)
            stable = stable+1 if settled else 0
            if stable >= 3:
                if cancelled: return dict(cancelled=True, stopped=True, frame_serial=seq)
                return {'arrived': True, 'frame_serial': seq, 'positions_rad': positions(snap).tolist()}
        raise TimeoutError('Reset 未取得双臂新反馈到位证据')

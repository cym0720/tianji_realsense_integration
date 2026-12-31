"""Tianji joint Reset: immutable deployment target, no persisted start or path."""
from functools import lru_cache
import hashlib
import json
import logging
import math
import time

import numpy as np

from .interpolation import smoothstep_interpolate
from .reset_feedback import StartMismatch, advanced, serials, verify_open
from .reset_scene import ResetScene, settings

FPS = 20
PLANNER = 'feedback-v2'  # routes issued before the waypoint margin are stale
ARRIVAL = .002


def stationary(snap, positions):
    verify_open(snap)
    if any(snap.arms[side].mode not in (0,1) for side in ('left','right')):
        raise StartMismatch('双臂不在可回位模式')
    if np.max(abs(positions(snap,'velocities_rad_s'))) > .005:
        raise StartMismatch('双臂未停稳')


def check_stationary(snapshot, positions, cancelled, clock):
    deadline = clock.monotonic()+.6
    previous = first = None
    count = 0
    while clock.monotonic() < deadline:
        if cancelled(): raise InterruptedError('回位已取消')
        snap = snapshot()
        stationary(snap,positions)
        if first is None: first = snap
        if snap.connection_generation != first.connection_generation:
            raise StartMismatch('回位前反馈连接变化')
        seq = serials(snap)
        if previous is None or advanced(seq,previous):
            count += 1
            previous = seq
            if count == 3: return snap
        clock.sleep(.02)
    raise StartMismatch('未取得双臂连续新反馈')


def check_anchor(first, snap, positions, cancelled):
    if cancelled(): raise InterruptedError('回位已取消')
    stationary(snap,positions)
    if (first.connection_generation != snap.connection_generation or
            not advanced(serials(snap),serials(first)) or
            np.max(abs(positions(snap)-positions(first))) > .0001):
        raise StartMismatch('规划期间双臂反馈变化，未执行规划路径，请重新 Reset')


def position_anchor(first, snapshot, positions, cancelled, clock=time):
    """BEGIN reply and 5761 are independent. Wait for settled position-mode frames."""
    deadline = clock.monotonic() + .6
    previous = serials(first)
    count = 0
    detail = '无新反馈'
    while clock.monotonic() < deadline:
        if cancelled():
            raise InterruptedError('切换位置模式时取消')
        snap = snapshot()
        if snap.connection_generation != first.connection_generation:
            raise StartMismatch('位置模式切换期间反馈连接变化')
        seq = serials(snap)
        modes = tuple(snap.arms[s].mode for s in ('left','right'))
        if not all(m in (0, 101, 1) for m in modes):
            raise StartMismatch(f'双臂模式异常 {modes}')
        speed = np.max(abs(positions(snap,'velocities_rad_s')))
        detail = f'模式={modes} 速度={speed:.6f}rad/s 帧={seq}'
        if modes != (1,1) or speed > .005:
            count = 0
            previous = seq
        elif advanced(seq,previous):
            check_anchor(first, snap, positions, cancelled)
            previous = seq
            count += 1
            if count == 3:
                return snap
        clock.sleep(.02)
    raise StartMismatch('位置模式未连续停稳：' + detail)


def vector(values):
    q = np.asarray(values)
    if q.shape != (14,) or q.dtype.kind not in 'fiu' or not np.isfinite(q).all():
        raise ValueError('expected 14 finite arm positions in radians')
    return q.astype(float)


def preset(target, limits, source, xml):
    lo, hi = np.asarray(limits).T
    lo, hi, t = vector(lo), vector(hi), vector(target)
    if np.any(lo >= hi) or np.any(t < lo) or np.any(t > hi):
        raise ValueError('回位目标超出实装限位')
    p = dict(planner=PLANNER, target_rad=t.tolist(), lower_rad=lo.tolist(), upper_rad=hi.tolist(),
             limits_source=source, model_xml=str(xml))
    raw = json.dumps([p,settings()], sort_keys=True, allow_nan=False).encode()
    p['f5_route_id'] = hashlib.sha256(raw).hexdigest()
    return p


def verify(p):
    limits = np.column_stack([p['lower_rad'],p['upper_rad']])
    expected = preset(p['target_rad'],limits,p['limits_source'],p['model_xml'])
    if p['planner'] != PLANNER or p['f5_route_id'] != expected['f5_route_id']:
        raise ValueError('动态回位目标或工作区已变化')


@lru_cache(maxsize=1)
def scene(xml):
    return ResetScene(xml)


def segment(start, target, bounds):
    speed, accel = bounds
    if not all(np.isfinite(v) and v > 0 for v in bounds):
        raise ValueError('invalid Reset profile')
    distance = np.max(np.abs(target-start))
    # Cubic peak speed and acceleration. Round upwards to whole control ticks.
    seconds = max(1.5*distance/speed, math.sqrt(6*distance/accel))
    ticks = math.ceil(seconds*FPS)+1
    return smoothstep_interpolate(start,target,ticks/FPS,FPS)


def plan(p, current, bounds, cancelled):
    verify(p)
    start, target = vector(current), vector(p['target_rad'])
    lo, hi = vector(p['lower_rad']), vector(p['upper_rad'])
    if np.any(start < lo) or np.any(start > hi):
        raise StartMismatch('当前关节超出实装限位，未下发')
    if np.max(abs(start-target)) <= ARRIVAL: return []
    inset = math.radians(settings()['interior_joint_margin_deg'])
    inner_lo, inner_hi = lo + inset, hi - inset
    if not math.isfinite(inset) or inset <= 0 or np.any(inner_lo >= inner_hi):
        raise StartMismatch('回位中间点关节余量无效，未下发')
    model = scene(p['model_xml'])
    for raised in (False, True):
        if cancelled(): raise InterruptedError('Reset 规划已取消')
        knots = []
        if raised:
            # Only free waypoints have this inset. Never clip the measured
            # start, the commissioned F5 target, or an already sampled path.
            knots = model.raised(start,target,inner_lo,inner_hi,cancelled)
            if np.any(knots < inner_lo) or np.any(knots > inner_hi):
                raise StartMismatch('回位中间点关节余量不足，未下发')
        points = np.vstack([start,*knots,target])
        if not np.isfinite(points).all() or np.any(points < lo) or np.any(points > hi):
            raise StartMismatch('规划超出关节限位，未下发')
        segments = [segment(a,b,bounds) for a,b in zip(points,points[1:])]
        # Directional margin, like MoveIt Servo jointVariablesToHalt. Check
        # the prospective samples before BEGIN, including the direct route.
        for _, qs in segments:
            dq = np.diff(qs,axis=0)
            outward = ((qs[1:] < inner_lo-1e-12) & (dq < -1e-12) |
                       (qs[1:] > inner_hi+1e-12) & (dq > 1e-12))
            if np.any(outward):
                i, j = np.argwhere(outward)[0]
                axis = ('左' if j < 7 else '右') + f'J{j%7+1}'
                raise StartMismatch(f'{axis} 在限位余量区继续向外 {math.degrees(qs[i+1,j]):.4f}°，未下发')
        if model.validate(segments,cancelled):
            logging.getLogger(__name__).info('Reset segments=%d duration=%.2fs',len(segments),sum(ts[-1] for ts,_ in segments))
            return segments
    if cancelled(): raise InterruptedError('Reset 规划已取消')
    raise StartMismatch(f'回位路径不可用：{model.reason}，未下发')

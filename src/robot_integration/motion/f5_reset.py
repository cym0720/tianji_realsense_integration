"""F5 arm-only route selection. No controller, motion client or persistent approval."""
from dataclasses import dataclass
import hashlib
import json
import time

import numpy as np


# Pin the deployed current route, including its reference, controller and mapping.
# This is a file identity, NOT a statement about physical clearance.
CURRENT_ID = '9a3bfb38e6cf3c2fdb41d9ea58c8aefb4b148e9d32a63b0ad828ea66d744eb37'


@dataclass(frozen=True)
class Candidate:
    name: str
    digest: str
    controller: str
    start: np.ndarray
    waypoints: np.ndarray
    target: np.ndarray
    durations: tuple

    def plan(self, target, limits):
        if not np.array_equal(target, self.target):
            raise ValueError('F5_002 与回位终点不同')
        lo, hi = np.asarray(limits, dtype=float).T
        if lo.shape != (14,) or not np.all(np.isfinite([lo, hi])) or np.any(lo >= hi):
            raise ValueError('invalid joint limits')
        points = np.vstack([self.start, self.waypoints, self.target])
        if np.any(points < lo) or np.any(points > hi):
            raise ValueError('回位轨迹超出在役限位')
        return dict(start_rad=self.start.tolist(), start_tolerance_rad=[.002]*14,
                    waypoints_rad=self.waypoints.tolist(), durations_s=list(self.durations),
                    target_rad=self.target.tolist(), lower_rad=lo.tolist(), upper_rad=hi.tolist(),
                    limits_source=self.controller, f5_route_id=self.digest)


def load_candidate(config, name, controller, reference):
    raw = (config/'f5-reset-candidates.json').read_bytes()
    spec = json.loads(raw)
    if name != 'current':
        raise ValueError('仅允许固定 current 轨迹')
    mapping = hashlib.sha256((config/'f5-registers.yaml').read_bytes()).hexdigest()
    if (spec['controller_sha256'], spec['mapping_sha256'], spec['f5_reference_sha256']) != (
            controller, mapping, reference):
        raise ValueError('控制器、映射或 F5 身份不一致')
    points = np.asarray([spec['starts_rad'][name], *spec['waypoints_rad'], spec['target_rad']])
    if points.shape != (4, 14) or points.dtype.kind not in 'fiu' or not np.isfinite(points).all():
        raise ValueError('F5 需要四组 14 维弧度向量')
    durations = tuple(spec['durations_s'])
    if len(durations) != 3 or any(type(t) is not int or t <= 0 for t in durations):
        raise ValueError('需要三段正整数秒时长')
    digest = hashlib.sha256(raw + b'\0' + name.encode()).hexdigest()
    if digest != CURRENT_ID:
        raise ValueError('固定轨迹文件已变化')
    return Candidate(name, digest, controller, points[0], points[1:3], points[3], durations)


def verify_fixed_plan(preset):
    """The worker checks the actual points, not just the ID carried by the proxy."""
    from pathlib import Path
    cfg = Path(__file__).resolve().parents[3] / 'configs/robots/tianji'
    spec = json.loads((cfg/'f5-reset-candidates.json').read_bytes())
    c = load_candidate(cfg, 'current', preset['limits_source'], spec['f5_reference_sha256'])
    if (preset['f5_route_id'] != CURRENT_ID or tuple(preset['durations_s']) != c.durations
            or not np.array_equal(preset['start_rad'], c.start)
            or not np.array_equal(preset['waypoints_rad'], c.waypoints)
            or not np.array_equal(preset['target_rad'], c.target)
            or not np.array_equal(preset['start_tolerance_rad'], [.002]*14)):
        raise ValueError('仅允许固定 current 轨迹')


def verify_open(snapshot):
    for side in ('left', 'right'):
        if (not snapshot.gripper_is_usable(side, 300_000_000) or
                snapshot.grippers[side].position_raw != 1000):
            raise RuntimeError(f'{side} 夹爪非已验证全开状态，Reset 不写夹爪')


def check_start(snapshot, preset, positions, cancelled, clock=time):
    """Require consecutive new, stationary feedback before asking for a motion lease."""
    first = snapshot()
    previous = None
    count = 0
    deadline = clock.monotonic() + .6
    snap = first
    while clock.monotonic() < deadline:
        if cancelled():
            raise RuntimeError('Reset 已取消，未申请控制权')
        if snap.connection_generation != first.connection_generation:
            raise RuntimeError('回位前反馈连接发生变化')
        verify_open(snap)
        if np.any(np.abs(positions(snap)-preset['start_rad']) > preset['start_tolerance_rad']):
            raise ValueError('不在固定轨迹起点，未下发')
        if np.max(np.abs(positions(snap, 'velocities_rad_s'))) > .005:
            raise RuntimeError('回位前双臂未停稳')
        serial = [snap.arms[s].frame_serial for s in ('left', 'right')]
        if previous is None or all(0 < (a-b) % 1_000_000 < 500_000 for a,b in zip(serial, previous)):
            previous = serial
            count += 1
            if count == 3:
                return snap
        clock.sleep(.02)
        snap = snapshot()
    raise TimeoutError('回位前未获取双臂连续新反馈')

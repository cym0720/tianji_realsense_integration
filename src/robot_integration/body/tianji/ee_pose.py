"""Cartesian endpoints for Tianji. No transport is opened by the solver."""
from dataclasses import dataclass
from pathlib import Path
import time
from threading import RLock
from types import MappingProxyType

import numpy as np

from ...information.robot import same_telemetry_session
from .controller_playback import play_on_controller
from .trajectory import JointTrajectory

SIDES = {'left': 'A', 'right': 'B'}
_VENDOR_LOCK = RLock()  # libKine has process-global robot slots.


def _array(value, shape):
    a = np.asarray(value)
    if a.shape != shape or a.dtype.kind not in 'fiu' or not np.isfinite(a).all():
        raise ValueError(f'expected finite numeric array {shape}')
    return a.astype(float)


def _transform(value):
    a = _array(value, (4, 4))
    r = a[:3, :3]
    if (not np.allclose(a[3], [0, 0, 0, 1], atol=1e-8, rtol=0) or
            not np.allclose(r.T @ r, np.eye(3), atol=1e-6, rtol=0) or
            abs(np.linalg.det(r) - 1) > 1e-6):
        raise ValueError('expected a proper rigid transform')
    return a


@dataclass(frozen=True)
class EEPose:
    """Absolute position in meters and unit quaternion (x,y,z,w), in frame."""
    frame: str  # arm_base, or a verified named reference
    tcp: str    # flange, or a verified named tool on this arm
    position_m: tuple
    quaternion_xyzw: tuple

    def matrix(self):
        x, y, z, w = q = _array(self.quaternion_xyzw, (4,))
        if abs(np.linalg.norm(q) - 1) > 1e-6:
            raise ValueError('quaternion must be unit length')
        x, y, z, w = q / np.linalg.norm(q)
        out = np.eye(4)
        out[:3, 3] = _array(self.position_m, (3,))
        out[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                       [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                       [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
        return out


@dataclass(frozen=True)
class EESolution:
    joints_rad: tuple
    fk_in_reference: tuple
    position_error_m: float
    rotation_error_rad: float
    min_singular_value: float


class MarvinKinematics:
    """Compute-only SDK; put the pinned vendor SDK_PYTHON directory on PYTHONPATH."""

    def __init__(self, model_file):
        from fx_kine import Marvin_Kine, FX_InvKineSolvePara

        path = Path(model_file).resolve(strict=True)
        if path.name != 'ccs_m6_40.MvKDCfg':
            raise ValueError('expected the verified M6 CCS 4.0 model file')
        self._robots = {}
        self._params = FX_InvKineSolvePara
        with _VENDOR_LOCK:
            for i, side in enumerate(SIDES):
                robot = Marvin_Kine()
                robot.log_switch(0)
                cfg = robot.load_config(i, str(path))
                if not cfg or cfg['TYPE'][i] != 1017:
                    raise ValueError('invalid CCS model')
                self._robots[side] = (robot, cfg['TYPE'][i], cfg['DH'][i],
                                      cfg['PNVA'][i], cfg['BD'][i])

    def _activate(self, side):
        robot, kind, dh, pnva, bd = self._robots[side]
        if not robot.initial_kine(kind, dh, pnva, bd) or not robot.remove_tool_kine():
            raise RuntimeError('cannot initialize flange kinematics')
        return robot

    def fk(self, side, q):
        with _VENDOR_LOCK:
            flange = _transform(self._activate(side).fk(np.rad2deg(q).tolist()))
        flange[:3, 3] *= .001
        return flange

    def ik(self, side, flange, seed):
        target = flange.copy()
        target[:3, 3] *= 1000
        with _VENDOR_LOCK:
            robot = self._activate(side)
            p = self._params()
            p.set_input_ik_target_tcp(target.ravel().tolist())
            p.set_input_ik_ref_joint(np.rad2deg(seed).tolist())
            result = robot.ik(p)
            if not result or result.m_Output_IsOutRange:
                raise ValueError('vendor IK did not find a reachable solution')
            if any(result.m_Output_IsDeg):
                raise ValueError('vendor IK reports singularity')
            if result.m_Output_IsJntExd or any(result.m_Output_JntExdTags):
                raise ValueError('vendor IK reports joint or coupled limit')
            return np.deg2rad(result.m_Output_RetJoint.to_list())


class EEPoseInterface:
    """Borrow the existing state reader. No gripper commands are supported.

    frames[side][name] = T_arm_base_reference; tools[side][name] = T_flange_TCP.
    Limits must come from the verified controller configuration (A/B radians).
    """

    def __init__(self, robot, model, joint_limits_rad, *, frames=None, tools=None,
                 max_age_s=.15, max_step_rad=.05, clock_ns=time.monotonic_ns):
        if not 0 < max_age_s <= .3 or not 0 < max_step_rad <= .1:
            raise ValueError('invalid feedback age or continuity bound')
        self.robot, self.model = robot, model
        self.age_ns, self.max_step, self.clock = int(max_age_s * 1e9), max_step_rad, clock_ns
        self.frames = self._named(frames, 'arm_base')
        self.tools = self._named(tools, 'flange')
        self.limits = {a: _array(joint_limits_rad[a], (7, 2)) for a in SIDES.values()}
        if any(np.any(x[:, 0] >= x[:, 1]) for x in self.limits.values()):
            raise ValueError('misordered joint limits')

    @staticmethod
    def _named(values, identity):
        values = values or {}
        if set(values) - set(SIDES) or any(identity in v for v in values.values()):
            raise ValueError('invalid side or reserved frame name')
        return {s: {identity: np.eye(4), **{k: _transform(v) for k, v in values.get(s, {}).items()}}
                for s in SIDES}

    def _seed(self, state, side):
        if state.arm != SIDES[side] or state.error_code != 0:
            raise ValueError(f'{side}: invalid arm or faulted feedback')
        if not 0 <= self.clock() - state.received_monotonic_ns <= self.age_ns:
            raise TimeoutError(f'{side}: stale feedback')
        q = _array(state.positions_rad, (7,))
        self._in_limits(side, q)
        return q

    def _in_limits(self, side, q):
        lo, hi = self.limits[SIDES[side]].T
        if np.any(q < lo) or np.any(q > hi):
            raise ValueError(f'{side}: joint limits exceeded')

    def _snapshot(self):
        health = self.robot.get_health()
        states = {s: self.robot.get_state(a) for s, a in SIDES.items()}
        if not same_telemetry_session(health, self.robot.get_health()):
            raise TimeoutError('feedback changed telemetry generation')
        return health, states

    def _conditioning(self, side, q):
        base = _transform(self.model.fk(side, q))
        columns = []
        step = 1e-5
        for dq in np.eye(7) * step:
            moved = _transform(self.model.fk(side, q + dq))
            dr = moved[:3, :3] @ base[:3, :3].T
            omega = np.array([dr[2, 1]-dr[1, 2], dr[0, 2]-dr[2, 0], dr[1, 0]-dr[0, 1]]) / 2
            columns.append(np.r_[moved[:3, 3] - base[:3, 3], .25 * omega] / step)
        return float(np.linalg.svd(np.asarray(columns).T, compute_uv=False)[-1])

    def reference_poses(self, frame_tools, *, feedback):
        """FK for delta-action anchors using the exact observed arm samples."""
        result = {}
        for side, (frame, tool) in frame_tools.items():
            q = self._seed(feedback[side], side)
            result[side] = (np.linalg.inv(self.frames[side][frame]) @
                            _transform(self.model.fk(side, q)) @ self.tools[side][tool])
        return result

    def solve_ee_pose(self, targets, *, feedback=None):
        """Validate one atomic batch, optionally seeded from the observed ArmStates."""
        targets = dict(targets)
        if not targets or set(targets) - set(SIDES):
            raise ValueError('target sides must be left and/or right')
        health, current = self._snapshot()
        states = current if feedback is None else dict(feedback)
        result = {}
        for side, goal in targets.items():
            seed = self._seed(states[side], side)
            fr, tcp = self.frames[side][goal.frame], self.tools[side][goal.tcp]
            ref_goal = goal.matrix()
            q = _array(self.model.ik(side, fr @ ref_goal @ np.linalg.inv(tcp), seed), (7,))
            self._in_limits(side, q)
            if np.max(np.abs(q - seed)) > self.max_step:
                raise ValueError(f'{side}: discontinuous IK branch')
            sigma = min(self._conditioning(side, seed), self._conditioning(side, q))
            if not np.isfinite(sigma) or sigma < .002:
                raise ValueError(f'{side}: near singularity')
            actual = np.linalg.inv(fr) @ _transform(self.model.fk(side, q)) @ tcp
            error = float(np.linalg.norm(actual[:3, 3] - ref_goal[:3, 3]))
            r = ref_goal[:3, :3].T @ actual[:3, :3]
            angle = float(np.arccos(np.clip((np.trace(r)-1)/2, -1, 1)))
            if error > .0005 or angle > .005:
                raise ValueError(f'{side}: FK residual exceeds tolerance')
            result[side] = EESolution(tuple(q.tolist()), tuple(map(tuple, actual.tolist())), error, angle, sigma)
        if not same_telemetry_session(health, self.robot.get_health()):
            raise TimeoutError('feedback changed during solve')
        for side in targets:
            self._seed(states[side], side)
        return MappingProxyType(result)

    def move_ee_pose(self, targets, *, config, client_factory):
        """Explicit writable commissioning API; uses the existing joint playback.

        Both arms are required by the existing controller protocol. A solution
        is not a collision-checked path. No client is created on solve failure.
        """
        if config.read_only or set(config.arms) != {'A', 'B'}:
            raise PermissionError('requires explicit writable dual-arm configuration')
        if set(targets) != set(SIDES):
            raise ValueError('execution requires both arms')
        for arm in SIDES.values():
            if not np.array_equal(self.limits[arm], _array(config.joint_limits_rad[arm], (7, 2))):
                raise ValueError('solver limits differ from execution limits')
        health, states = self._snapshot()
        result = self.solve_ee_pose(targets, feedback=states)
        latest_health, latest = self._snapshot()
        if not same_telemetry_session(health, latest_health):
            raise TimeoutError('feedback connection changed before arbitration')
        for side in SIDES:
            seed = self._seed(states[side], side)
            now = self._seed(latest[side], side)
            q = np.asarray(result[side].joints_rad)
            if np.max(np.abs(now - seed)) > .002 or np.max(np.abs(q - now)) > self.max_step:
                raise ValueError(f'{side}: feedback changed before arbitration')
        trajectory = JointTrajectory('approved-ee-target', np.array([0.0]),
                                     np.array([[result[s].joints_rad for s in SIDES]]))
        with client_factory(port=config.control_port, timeout_s=8) as client:
            return play_on_controller(trajectory, config, self.robot, client)

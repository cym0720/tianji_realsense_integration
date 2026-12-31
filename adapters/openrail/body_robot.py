"""OpenRAIL RobotBody backed by the Tianji controller's shared service."""
from contextlib import ExitStack
import time
import numpy as np

from client.robots.base_robot import RobotBase
from robot_integration.controller_client import ControllerClient
from .motion import MotionSession


class RobotBody(RobotBase):
    def __init__(self, config):
        super().__init__(config)
        self._max_age_s = float(config.get('max_state_age_s', .3))
        self._period_s = 1.0 / float(config.get('observation_fps', 30))
        if not 0 < self._max_age_s <= 2 or not 0 < self._period_s <= 1:
            raise ValueError('invalid observation timing')
        mode = config.get('observation_mode', 'state_only')
        if mode not in ('state_only', 'whole_body'):
            raise ValueError('invalid observation_mode')
        if mode == 'whole_body' and config.get('enable_motion', False):
            raise ValueError('whole_body is read-only during integration')
        with ExitStack() as resources:
            self._client = ControllerClient(str(config.get('controller_host', '192.168.1.190')),
                                            int(config.get('telemetry_port', 5761)))
            resources.callback(self._client.close)
            self._client.start()
            self._motion = MotionSession(self._snapshot, port=int(config.get('control_port', 5762)),
                                         enabled=config.get('enable_motion', False),
                                         idle_s=float(config.get('motion_idle_s', 1.0)),
                                         max_delta_rad=float(config.get('max_target_delta_rad', .05)))
            resources.callback(self._motion.close)
            self.current_state = None
            self._last_sequence = None
            self._last_device_samples = None
            self._last_time = 0.0
            self._whole_body_sync = None
            self._ee_pose = None
            self._ee_anchors = {}
            if (ee := config.get('ee_pose')) is not None:
                if mode != 'whole_body' or config.get('enable_motion') is not False:
                    raise PermissionError('pose gate requires explicit read-only whole_body')
                from robot_integration.body.tianji.ee_pose import EEPoseInterface, MarvinKinematics
                from .ee_feedback import BorrowedFeedback
                self._ee_pose = EEPoseInterface(BorrowedFeedback(self), MarvinKinematics(ee['model_file']),
                                                 ee['joint_limits_rad'], frames=ee.get('frames'),
                                                 tools=ee.get('tools'))
            if mode == 'whole_body':
                from .whole_body import start_whole_body
                start_whole_body(self, config, resources)
            self._resources = resources.pop_all()

    def _snapshot(self):
        snap = self._client.get_snapshot(max_age_s=self._max_age_s)
        if snap is None:
            raise TimeoutError('controller telemetry unavailable or stale')
        for side in ('left', 'right'):
            if not snap.device_is_fresh('arms', side, int(self._max_age_s * 1e9)):
                raise TimeoutError(f'{side} arm telemetry unavailable or stale')
            if snap.arms[side].error_code:
                raise RuntimeError(f'{side} arm fault: {snap.arms[side].error_code}')
        return snap

    @property
    def status_reader(self):
        """Borrow the adapter-owned reader for a synchronized observation source."""
        return self._client

    def attach_synchronized_observations(self, synchronizer, *, camera_roles):
        """Share this adapter's 5761 reader; a second subscriber can block delivery."""
        if getattr(synchronizer, 'status', None) is not self._client:
            raise ValueError('synchronizer must share the adapter status reader')
        if camera_roles is None or set(camera_roles.names()) != synchronizer.camera_names:
            raise ValueError('the three configured camera roles must match the synchronizer')
        self._whole_body_sync = synchronizer
        self._camera_roles = camera_roles
        self.current_state = None

    def _ee_observed_feedback(self, stamp):
        if self._ee_pose is None:
            raise PermissionError('read-only pose gate is not enabled')
        generation, states = self._ee_anchors[stamp]
        if generation != self._snapshot().connection_generation:
            raise TimeoutError('observation telemetry generation ended')
        return states

    def ee_reference_poses(self, stamp, frame_tools):
        return self._ee_pose.reference_poses(frame_tools, feedback=self._ee_observed_feedback(stamp))

    def solve_ee_pose(self, stamp, targets):
        return dict(self._ee_pose.solve_ee_pose(targets, feedback=self._ee_observed_feedback(stamp)))

    def retrieve_observation(self):
        if self._whole_body_sync is not None:
            from robot_integration.information.openrail_observation import openrail_observation
            sync = self._whole_body_sync.sample().observation
            result = openrail_observation(sync, camera_roles=self._camera_roles)
            if result is not None and self._ee_pose is not None:
                from robot_integration.information.robot import ArmState
                from .ee_feedback import SIDES
                entry = {}
                for side, arm in sync.arms.items():
                    p = sync.timing['arm.' + side]
                    entry[side] = ArmState(SIDES[side], arm.positions_rad, arm.velocities_rad_s,
                                           arm.frame_serial, arm.mode, arm.error_code,
                                           min(p.host_receive_ns, p.mapped_host_ns or p.host_receive_ns))
                generations = {sync.timing['arm.' + side].generation for side in entry}
                if len(generations) != 1:
                    raise RuntimeError('observation combines telemetry generations')
                self._ee_anchors[result['ref_timestamp']] = (generations.pop(), entry)
                while len(self._ee_anchors) > 64:
                    self._ee_anchors.pop(next(iter(self._ee_anchors)))
            self.current_state = None if result is None else result['obs.state'].copy()
            return result
        if time.monotonic() - self._last_time < self._period_s:
            return None
        try:
            snap = self._snapshot()
        except (TimeoutError, ValueError):
            self.current_state = None
            return None
        identity = (snap.connection_generation, snap.sequence)
        if identity == self._last_sequence:
            return None
        # A 16-element policy observation must not fabricate an offline gripper value.
        if any(not snap.gripper_is_usable(side, int(self._max_age_s * 1e9)) for side in ('left', 'right')):
            self.current_state = None
            return None
        samples = (tuple(snap.arms[s].frame_serial for s in ('left', 'right')),
                   tuple(snap.grippers[s].controller_receive_ns for s in ('left', 'right')))
        if self._last_device_samples is not None and self._last_sequence[0] == identity[0]:
            arms, grips = self._last_device_samples
            if (any(not 0 < (a-b) % 1_000_000 < 500_000 for a, b in zip(samples[0], arms)) or
                    any(a <= b for a, b in zip(samples[1], grips))):
                return None
        state = np.asarray(snap.arms['left'].positions_rad + snap.arms['right'].positions_rad +
                           tuple(snap.grippers[s].position_raw / 1000.0 for s in ('left', 'right')), dtype=np.float32)
        velocity = np.asarray(snap.arms['left'].velocities_rad_s + snap.arms['right'].velocities_rad_s, dtype=np.float32)
        self.current_state = state.copy()
        self._last_device_samples = samples
        self._last_sequence, self._last_time = identity, time.monotonic()
        # Controller timestamps belong to another clock; use host receive time.
        result = {'ref_timestamp': snap.host_receive_ns, 'obs.state': state, 'obs.velocity': velocity}
        for side in ('left', 'right'):
            g = snap.grippers[side]
            result['gripper.' + side] = (None if not snap.device_is_fresh('grippers', side, int(self._max_age_s * 1e9))
                                         else {'position_raw': g.position_raw, 'initialized': g.initialization_state,
                                               'grasp_state': g.grasp_state})
        return result

    def control_robot(self, action):
        action = tuple(action)
        if len(action) != 16:
            raise ValueError('action requires 14 joint positions and two normalized raw gripper positions')
        self._motion.send(action[:14], action[14:])

    def execute_action(self, data):
        if not isinstance(data, dict) or not data or not set(data) <= {'arm', 'gripper'}:
            raise ValueError('expected arm and/or gripper targets')
        if 'arm' in data:
            arms = data['arm']
        else:
            snap = self._snapshot()
            arms = snap.arms['left'].positions_rad + snap.arms['right'].positions_rad
        self._motion.move_to(arms, data.get('gripper'))

    def end_control(self):
        self._motion.finish()

    def close(self):
        self._resources.close()

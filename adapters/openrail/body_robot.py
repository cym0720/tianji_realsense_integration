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
        if mode == 'whole_body' and config.get('enable_motion', False) and not (config.get('field_authority') in ('reset','policy','both') and config.get('async_reset') is True):
            raise ValueError('whole_body is read-only during integration')
        with ExitStack() as resources:
            self._client = ControllerClient(str(config.get('controller_host', '192.168.1.190')),
                                            int(config.get('telemetry_port', 5761)))
            resources.callback(self._client.close)
            self._client.start()
            self._motion = MotionSession(self._snapshot, port=int(config.get('control_port', 5762)),
                                         enabled=config.get('enable_motion', False),
                                         profiles=config.get('motion_profiles'),
                                         idle_s=float(config.get('motion_idle_s', 1.0)),
                                         max_delta_rad=float(config.get('max_target_delta_rad', .05)))
            resources.callback(self._motion.close)
            self.current_state = None
            self._last_sequence = None
            self._last_device_samples = None
            self._last_time = 0.0
            self._whole_body_sync = None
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

    def retrieve_observation(self):
        if self._whole_body_sync is not None:
            from robot_integration.information.openrail_observation import openrail_observation
            sample = self._whole_body_sync.sample()
            if self.config.get('include_readonly_evidence', False) and hasattr(sample,'reasons'):
                from robot_integration.diagnostics.observe_window import ObserveWindow
                if not hasattr(self, '_observe_window'):
                    self._observe_window = ObserveWindow()
                self._observe_window.record(sample)
            observation = sample.observation
            result = openrail_observation(observation, camera_roles=self._camera_roles)
            if result is not None and self.config.get('include_readonly_evidence', False):
                from copy import deepcopy
                from robot_integration.information.openrail_observation import timing_evidence
                evidence = timing_evidence(observation, camera_roles=self._camera_roles)
                evidence['active_profiles'] = {
                    role: deepcopy(self._whole_body_sync.camera_source.backends[name].active_profiles)
                    for role, name in evidence['camera_bindings'].items()}
                evidence['camera_frames'] = {
                    role: {key: getattr(observation.cameras.frames[name], key) for key in
                           ('number', 'device_timestamp_ms', 'timestamp_domain', 'received_monotonic_ns', 'generation', 'data_epoch')}
                    for role, name in evidence['camera_bindings'].items()}
                result['readonly_evidence'] = evidence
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

    def _exclude_reset(self):
        job = getattr(self, '_reset_job', None)
        if job and (job.thread.is_alive() or job.result.get('error')):
            raise RuntimeError('Reset active or faulted')

    def reset_progress(self, cancel=False):
        return self._reset_job.status(cancel)

    def clear_reset_fault(self, fault_id):
        from robot_integration.motion.reset_feedback import confirm_clear
        result = confirm_clear(getattr(self, '_reset_job', None), fault_id)
        self._reset_job = None
        return result

    def check_policy_start(self,target):
        self._exclude_reset()
        from .tianji_reset import positions,vector
        snap=self._snapshot()
        if any(not snap.gripper_is_usable(s,int(self._max_age_s*1e9)) for s in ('left','right')):
            raise RuntimeError('夹爪未就绪')
        if np.max(np.abs(positions(snap)-vector(target)))>.002 or np.max(np.abs(positions(snap,'velocities_rad_s')))>.005:
            raise RuntimeError('未在 F5 起点停稳')
        return True

    def prepare_f5(self):
        from robot_integration.motion.dynamic_reset import scene, verify
        if self.config.get('field_authority') != 'both':
            raise PermissionError('F5 policy not enabled')
        route = self.config['reviewed_reset']
        verify(route)
        scene(route['model_xml'])

    def begin_f5(self, ref, observed, chunk):
        from robot_integration.motion.f5_control import Window
        self._exclude_reset()
        self.prepare_f5()
        route = self.config['reviewed_reset']
        self.check_policy_start(route['target_rad'])
        job = getattr(self, '_policy_job', None)
        if job and (job.thread.is_alive() or not job.result['released'] or ref <= job.ref):
            raise RuntimeError('F5 busy, unreleased or repeated window')
        self._policy_job = Window(self._motion, self._snapshot, route, ref, observed, chunk)
        self._policy_job.thread.start()

    def f5_progress(self):
        return self._policy_job.status()

    def control_robot(self, action):
        if (self.config.get('reviewed_reset') or {}).get('planner') and self.config.get('field_authority') == 'both':
            raise PermissionError('F5 requires a validated policy window')
        if self.config.get('field_authority') == 'reset': raise PermissionError('policy disabled')
        self._exclude_reset()
        action = tuple(action)
        if len(action) != 16:
            raise ValueError('action requires 14 joint positions and two normalized raw gripper positions')
        self._motion.send(action[:14], action[14:])

    def execute_action(self, data):
        self._exclude_reset()
        if self.config.get('field_authority'): raise PermissionError('manual targets disabled')
        if not isinstance(data, dict) or not data or not set(data) <= {'arm', 'gripper'}:
            raise ValueError('expected arm and/or gripper targets')
        if 'arm' in data:
            arms = data['arm']
        else:
            snap = self._snapshot()
            arms = snap.arms['left'].positions_rad + snap.arms['right'].positions_rad
        self._motion.move_to(arms, data.get('gripper'))

    def reset_robot(self, target_pose=None, mode='default'):
        policy = getattr(self, '_policy_job', None)
        if policy and (policy.thread.is_alive() or not policy.result['released']):
            raise RuntimeError('F5 still owns motion')
        if target_pose is not None or mode != 'default':
            raise ValueError('Reset only accepts the installed default preset')
        self._exclude_reset()
        if self.config.get('async_reset', False):
            from .reset_job import ResetJob
            self._reset_job = ResetJob(self._motion,self._snapshot,self.config.get('reviewed_reset'))
            self._reset_job.thread.start()
            return self._reset_job.status()
        from .tianji_reset import reset_arms
        return reset_arms(self._motion, self._snapshot, self.config.get('reviewed_reset'))

    def end_control(self):
        policy = getattr(self, '_policy_job', None)
        if policy:
            policy.stop()
        job = getattr(self, '_reset_job', None)
        if job and job.thread.is_alive():
            job.stop.set()
            job.thread.join(timeout=1)
            if job.thread.is_alive(): raise TimeoutError('Reset 停止未确认')
        self._motion.finish()

    def close(self):
        try: self.end_control()
        finally: self._resources.close()

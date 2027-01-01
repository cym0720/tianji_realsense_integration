"""Test-only worker: real adapter methods, no controller socket or cameras."""
from types import SimpleNamespace as NS
from client.robots.base_robot import RobotBase
from adapters.openrail.body_robot import RobotBody as Tianji
from adapters.openrail.motion import MotionSession


class RobotBody(Tianji):
    def __init__(self, config):
        RobotBase.__init__(self, config)
        self.events = []
        self._max_age_s = .3
        self.q = list(config.get('test_feedback', config.get('reviewed_reset', {}).get('start_rad', [0.]*14)))
        self.frames = None
        if config.get('test_rgb'):
            from pathlib import Path
            import json
            folder = Path(config['test_rgb'])
            self.frames = iter(sorted(folder.glob('*.rgb')))
            self.recorded_obs = {}
            if config.get('test_paired'):
                with (folder/'records.jsonl').open() as rows:
                    for row in map(json.loads, rows):
                        self.recorded_obs[row['ref']] = row['obs']
        self.seq = 0
        self._motion = MotionSession(self._snapshot, enabled=True, client_factory=self.fake,
                                     profiles=config.get('motion_profiles'))

    def fake(self, **kwargs):
        def target(pair):
            self.q = list(pair['A'])+list(pair['B'])
            self.events.append(self.q)
        return NS(connect=lambda: None, begin_motion=lambda: self.events.append('BEGIN'),
                  send_joint_target=target, send_gripper_target=lambda *args: self.events.append('GRIP'),
                  finish_motion=lambda: self.events.append('END'), close=lambda: None)

    def _snapshot(self):
        self.seq += 1
        return NS(connection_generation=1, gripper_is_usable=lambda side, age: True,
                  grippers={s:NS(position_raw=1000) for s in ('left','right')},
                  arms={s: NS(frame_serial=self.seq,mode=1,error_code=0,
                  positions_rad=self.q[i:i+7], velocities_rad_s=[0.]*7)
                  for s,i in [('left',0),('right',7)]})

    def _send_policy(self, action):
        if self.config.get('test_control_error') and len(self.events) >= 22 and 'END' not in self.events:
            from pathlib import Path
            if not Path(self.config.test_control_error).exists():
                raise ValueError('isolated test: rejected control target')
        super()._send_policy(action)

    def history(self):
        return self.events.copy()

    def retrieve_observation(self):
        if not self.config.get('test_rolling'):
            return None
        import time
        import numpy as np
        from adapters.openrail.box600_live_diagnostic import TIMING
        time.sleep(.024)
        state = self.q+[1.,1.]
        if self.frames:
            frame = next(self.frames)
            images = np.fromfile(frame,dtype=np.uint8).reshape(3,360,640,3)
            # Recorded sensor replay, NOT simulated closed-loop feedback.
            # The isolated actuator still tracks commands independently.
            if self.config.get('test_paired'):
                state = self.recorded_obs[int(frame.stem)]
        else:
            images = np.zeros((3,360,640,3),np.uint8)
        return {'obs.state': np.array(state,dtype=np.float32),
                'ref_timestamp':time.monotonic_ns(),
                'readonly_evidence':{'timing':{k:{'reused':False} for k in TIMING}},
                **{'cam.'+k:image for k,image in zip(('head','hand_left','hand_right'),images)}}

    def close(self):
        self.end_control()
        self._motion.close()
        if self.config.get('test_control_error'):
            from pathlib import Path
            import json
            Path(self.config.test_control_error).write_text(json.dumps(self.events))

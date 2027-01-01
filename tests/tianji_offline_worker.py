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

    def history(self):
        return self.events.copy()

    def retrieve_observation(self):
        if not self.config.get('test_rolling'):
            return None
        import time
        import numpy as np
        from adapters.openrail.box600_live_diagnostic import TIMING
        time.sleep(.024)
        return {'obs.state': np.array(self.q+[1.,1.],dtype=np.float32),
                'ref_timestamp':time.monotonic_ns(),
                'readonly_evidence':{'timing':{k:{'reused':False} for k in TIMING}},
                **{'cam.'+k:np.zeros((360,640,3),np.uint8) for k in ('head','hand_left','hand_right')}}

    def close(self):
        self.end_control()
        self._motion.close()

"""Fault injection at the observed F5 transition; not captured field telemetry."""
from types import SimpleNamespace as NS
import numpy as np
import pytest
from adapters.openrail import motion, tianji_reset
from adapters.openrail.motion_limits import settings
from test_f5_interpolated_reset import candidate, checked
from test_openrail_motion import FakeClient


@pytest.mark.parametrize('case', ['transient','persistent','actual','cancel','frozen'])
def test_feedback_pacing(monkeypatch,case):
    c=candidate()
    clock=NS(t=1.,seq=0,q=c.start.copy(),writes=[],held=0)
    def sleep(dt):
        clock.t+=dt
    clock.sleep=sleep; clock.monotonic=lambda: clock.t
    for module in motion,tianji_reset:
        monkeypatch.setattr(module,'time',clock)
    class Client(FakeClient):
        def send_joint_target(self,targets):
            clock.q=np.array(targets['A']+targets['B'])
            clock.writes.append((clock.t,clock.q.copy()))
    def snap():
        clock.seq+=1
        q=clock.q.copy()
        if len(clock.writes)==252 and clock.t-clock.writes[-1][0]>.049:
            clock.held+=1
            if case=='actual':q[2]-=.0101
            elif case=='persistent' or (case in ('cancel','transient') and clock.held==1):q[2]-=.008
        else: clock.prev=clock.seq
        arms={side:NS(positions_rad=tuple(q[i:i+7]),velocities_rad_s=(0.,)*7,
                      frame_serial=clock.prev if case=='frozen' and i and len(clock.writes)==252 else clock.seq)
              for side,i in [('left',0),('right',7)]}
        return NS(connection_generation=1,arms=arms,grippers={s:NS(position_raw=1000) for s in arms},
                  gripper_is_usable=lambda *_:True)
    m=motion.MotionSession(snap,enabled=True,client_factory=Client,profiles=settings())
    job=NS(done=0,released=False,cancelled=lambda:case=='cancel' and clock.held>0)
    try:
        if case in ('persistent','actual','frozen'):
            with pytest.raises(RuntimeError,match='反馈未推进' if case=='frozen' else '251.*左J3.*last=.*next='):
                tianji_reset.reset_arms(m,snap,checked(c),job)
            assert job.done==250
            if case=='actual':assert clock.held==1
            if case=='persistent':assert 1<clock.held<30
        else:
            result=tianji_reset.reset_arms(m,snap,checked(c),job)
            if case=='cancel':assert job.done==250 and result['stopped']
            else:
                assert result['arrived'] and job.done==1880
                assert clock.writes[252][0]-clock.writes[251][0]>.051
                assert min(np.diff([t for t,_ in clock.writes[1:]]))>=.05-1e-9
        assert len(clock.writes)==job.done+2 and job.released
        assert Client.instances[-1].commands==['connect','begin','finish']
    finally:m.close()

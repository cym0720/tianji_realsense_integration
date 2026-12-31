from types import SimpleNamespace as NS
import pytest
from adapters.openrail import motion,tianji_reset
from adapters.openrail.motion_limits import settings
from test_openrail_motion import FakeClient

@pytest.mark.parametrize('delay,cancel_at',[(0,None),(.006,None),(.006,465)])
def test_long_clock(monkeypatch,delay,cancel_at):
    clock=NS(t=1.,ticks=0)
    def sleep(dt):
        clock.t+=dt
        if abs(dt-.05)<1e-6:
            clock.ticks+=1
            clock.t+=delay*(clock.ticks%2)
    clock.sleep=sleep;clock.monotonic=lambda:clock.t
    for mod in (motion,tianji_reset):monkeypatch.setattr(mod,'time',clock)
    class Client(FakeClient):
        def send_joint_target(self,targets):
            self.send_times.append(clock.t)
            self.commands.append(targets)
            clock.q=targets['A']+targets['B']
    clock.q=(-2.67,)*14
    def snap():
        snap.seq+=1
        q=clock.q
        return NS(connection_generation=1,arms={k:NS(frame_serial=snap.seq,positions_rad=q[i:i+7],velocities_rad_s=(0.,)*7) for k,i in [('left',0),('right',7)]})
    snap.seq=0
    m=motion.MotionSession(snap,enabled=True,client_factory=Client,profiles=settings())
    job=NS(done=0,released=False,cancelled=lambda:cancel_at is not None and clock.ticks>=cancel_at)
    p=dict(mapping_source='test',limits_source='test',route_source='test',lower_rad=[-3]*14,upper_rad=[3]*14,start_rad=[-2.67]*14,start_tolerance_rad=[0]*14,waypoints_rad=[],target_rad=[1.855]*14,durations_s=[100.])
    try:
        r=tianji_reset.reset_arms(m,snap,p,job)
        c=FakeClient.instances[-1]
        assert job.released and c.commands[-1]=='finish' and c.commands.count('begin')==1
        assert all(b-a>=.05-1e-9 for a,b in zip(c.send_times[1:],c.send_times[2:]))
        if cancel_at:assert r['stopped'] and r['cancelled'] and job.done==cancel_at-1
        else:assert r['arrived'] and job.done==2000 and c.send_times[-1]-c.send_times[1]==pytest.approx(100+1000*delay)
    finally:m.close()

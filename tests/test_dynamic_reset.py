"""Dynamic Reset uses the real execution loop with a fake motion transport only."""
from types import SimpleNamespace as NS
import os
import numpy as np
import pytest
from adapters.openrail import motion, tianji_reset
from adapters.openrail.motion_limits import settings
from test_openrail_motion import FakeClient
from test_f5_interpolated_reset import candidate
from robot_integration.motion import dynamic_reset as dyn


def test_retime_and_replan():
    previous = 0.
    for distance in (.006, .25, 1.2):
        q = np.zeros(14); q[11] = -distance
        ts, path = dyn.segment(q, np.zeros(14), (.07, .12))
        np.testing.assert_array_equal(path[[0,-1]], [q, np.zeros(14)])
        assert np.allclose(np.diff(ts), .05)
        assert 1.5*distance/ts[-1] <= .07 and 6*distance/ts[-1]**2 <= .12
        if distance > .006:
            assert ts[-1] > previous
        previous = ts[-1]


def test_dynamic_job(monkeypatch):
    c = candidate()
    spec = dyn.preset(c.target, [[-3,3]]*14, 'test', 'model')
    class Scene:
        def validate(self, segments, cancelled): return True
    monkeypatch.setattr(dyn, 'scene', lambda *_: Scene())
    clock = NS(t=0., seq=0, q=c.target.copy(), generation=1)
    clock.monotonic=lambda: clock.t
    clock.sleep=lambda dt: setattr(clock, 't', clock.t+dt)
    for mod in (motion, tianji_reset): monkeypatch.setattr(mod, 'time', clock)
    class Client(FakeClient):
        def cancel_before_target(self):
            self.commands.append('cancel'); self.close()
        def send_joint_target(self, targets):
            clock.q = np.array(targets['A']+targets['B']); self.commands.append(clock.q)
    def snap():
        clock.seq += 1
        return NS(connection_generation=clock.generation, arms={s:NS(frame_serial=clock.seq,mode=1,
            positions_rad=tuple(clock.q[i:i+7]), velocities_rad_s=(0.,)*7) for s,i in [('left',0),('right',7)]},
            grippers={s:NS(position_raw=1000) for s in ('left','right')}, gripper_is_usable=lambda *_:True)
    m=motion.MotionSession(snap,enabled=True,client_factory=Client,profiles=settings())
    def run(stop=10000):
        job = NS(done=0, released=False, cancelled=lambda:job.done>=stop)
        return tianji_reset.reset_arms(m,snap,spec,job)
    try:
        n=len(Client.instances)
        assert run()['arrived'] and len(Client.instances)==n
        clock.q[11] += np.radians(20.063)
        assert run(12)['stopped']
        stopped=clock.q.copy()
        assert run()['arrived']
        assert len(Client.instances)==n+2
        np.testing.assert_array_equal(Client.instances[-1].commands[2],stopped)
        np.testing.assert_allclose(clock.q,c.target)
        clock.q[1] += .05
        with monkeypatch.context() as ctx:
            job = NS(done=0, released=False, stop=False, cancelled=lambda:job.stop)
            def stop_during_prepare(*args):
                job.stop=True
                raise InterruptedError('stop before first target')
            ctx.setattr(tianji_reset,'position_anchor',stop_during_prepare)
            result=tianji_reset.reset_arms(m,snap,spec,job)
            assert result==dict(cancelled=True,started=False,stopped=True) and job.released
            assert m._failure is None and m._client is None
            assert Client.instances[-1].commands==['connect','begin','cancel','close']
        n+=1
        def drift(*_): clock.q[2]+=.01; return True
        monkeypatch.setattr(Scene,'validate',drift)
        with pytest.raises(ValueError,match='变化'): run()
        assert len(Client.instances)==n+2
    finally: m.close()


def test_reset_knots_retreat_from_j6_boundary(monkeypatch):
    # Field trace: the planner asked for -59.0756 deg while J6 held at -58.5.
    lo = np.radians([-170,-120,-170,-145,-170,-60,-90]*2)
    hi = np.radians([170,120,170,60,170,60,90]*2)
    current, target = np.zeros(14), np.zeros(14)
    current[[5,12]] = np.radians([-58.50001,-58.5])
    target[[5,12]] = np.radians([-53.6125,-56.3327])
    spec = dyn.preset(target, np.column_stack([lo,hi]), 'test', 'model')
    class Scene:
        violate = False
        def validate(self, segments, cancelled): return len(segments)>1
        def raised(self,a,z,lower,upper,cancelled):
            q = (a+z)/2
            q[[5,12]] = lower[[5,12]]
            if self.violate: q[12] = np.radians(-59.0756)
            return [q]
    model = Scene()
    monkeypatch.setattr(dyn,'scene',lambda *_:model)
    path = dyn.plan(spec,current,(.069,.12),lambda:False)
    qs = np.vstack([q for _,q in path])
    np.testing.assert_array_equal(qs[0],current)
    np.testing.assert_array_equal(qs[-1],target)
    assert np.all(np.diff(qs[:,[5,12]],axis=0)>=-1e-12)
    assert np.all(path[0][1][-1,[5,12]] >= np.radians(-58)-1e-12)
    model.violate = True
    with pytest.raises(ValueError,match='余量'):
        dyn.plan(spec,current,(.069,.12),lambda:False)


@pytest.mark.parametrize('side', [-1,1])
def test_boundary_direction_applies_to_direct_reset(monkeypatch,side):
    limits = [[-3,3]]*14
    limits[5] = np.radians([-60,60]).tolist()
    start = np.zeros(14); start[5] = np.radians(side*58.5)
    target = start.copy(); target[0] = .2
    monkeypatch.setattr(dyn,'scene',lambda *_:NS(validate=lambda *_: True))
    def plan():
        return dyn.plan(dyn.preset(target,limits,'test','model'),start,(.069,.12),lambda:False)
    assert plan()  # holding a boundary joint is allowed
    target[5] = np.radians(side*59)
    with pytest.raises(ValueError,match='余量'):
        plan()
    target[5] = np.radians(side*56)
    assert plan()  # moving out of the buffer is allowed
    start[5] = np.radians(side*50)
    target[5] = np.radians(side*58.25)
    with pytest.raises(ValueError,match='余量'):
        plan()  # do not enter the buffer, even from a nominal start


def test_geometry_and_live_retiming():
    xml=os.getenv('TIANJI_RESET_XML')
    if not xml: pytest.skip('requires external Marvin + AG160 + D405 model')
    c=candidate(); limits=dyn.scene(xml).m.jnt_range[dyn.scene(xml).idx].tolist()
    spec=dyn.preset(c.target, limits, 'test', xml)
    q=c.start.copy(); q[11]-=np.radians(20.063)
    segments=dyn.plan(spec,q,(.069,.12),lambda:False)
    assert len(segments)>1
    model = dyn.scene(xml)
    m = model.m
    for ids,others in (model.parts,model.parts[::-1]):
        links = [i for i in ids if m.geom_contype[i] >= 32]
        assert len(links) == 7
        assert all(m.geom_contype[i] & m.geom_conaffinity[j] for i in links for j in others if m.geom_contype[j] >= 32)
    with pytest.raises(InterruptedError): dyn.plan(spec,q,(.069,.12),lambda:True)
    with pytest.raises(ValueError,match='限位'): dyn.plan(spec,q+10,(.069,.12),lambda:False)
    np.testing.assert_array_equal(segments[0][1][0],q)
    np.testing.assert_array_equal(segments[-1][1][-1],c.target)
    q=c.target.copy(); q[0]+=.008
    assert len(dyn.plan(spec,q,(.069,.12),lambda:False))==1

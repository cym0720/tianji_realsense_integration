"""No sockets. Exercise the field candidate through the actual Reset loop."""
from types import SimpleNamespace as NS
import numpy as np
import pytest
from adapters.openrail import motion, tianji_reset
from adapters.openrail.box600_field import CFG, INI_HASH
from adapters.openrail.field_control import F5_SHA256
from adapters.openrail.motion_limits import settings
from test_openrail_motion import FakeClient


def candidate(name='current'):
    from robot_integration.motion.f5_reset import load_candidate
    return load_candidate(CFG, name, INI_HASH, F5_SHA256)


def checked(c):
    return c.review(c.target, [[-3,3]]*14, 'test fixture only: axes', 'test fixture only: clearance', c.digest)


def test_no_implicit_approval_or_target_override():
    c=candidate()
    other=candidate('original')
    assert c.digest != other.digest and abs(c.start-other.start).max()>.35
    for zero,clearance,digest in [('', 'table',c.digest),('axis','',c.digest),('axis','table',other.digest)]:
        with pytest.raises(ValueError): c.review(c.target,[[-3,3]]*14,zero,clearance,digest)
    with pytest.raises(ValueError): c.review(c.target+.01,[[-3,3]]*14,'axes','table',c.digest)
    with pytest.raises(ValueError): candidate('../current')
    with pytest.raises(ValueError,match='身份'):
        from robot_integration.motion.f5_reset import load_candidate
        load_candidate(CFG,'current','wrong',F5_SHA256)


def test_review_is_session_only(monkeypatch):
    from robot_integration.motion.f5_reset import confirm_route
    c = candidate()
    monkeypatch.setattr('sys.stdin.isatty', lambda: False)
    with pytest.raises(RuntimeError): confirm_route(c,c.target,[[-3,3]]*14)
    monkeypatch.setattr('sys.stdin.isatty', lambda: True)
    for digest in ('no', c.digest):
        answers = iter(['axis evidence','clearance evidence',digest])
        monkeypatch.setattr('builtins.input',lambda _:next(answers))
        if digest=='no':
            with pytest.raises(ValueError): confirm_route(c,c.target,[[-3,3]]*14)
        else:
            result = confirm_route(c,c.target,[[-3,3]]*14)
            assert result==c.review(c.target,[[-3,3]]*14,'axis evidence','clearance evidence',c.digest)


def test_reset_only_no_infer_or_policy():
    from adapters.openrail.box600_field import allowed_actions
    assert allowed_actions(checked(candidate()),False)=={
        '/api/client/observe/start','/api/client/stop','/api/client/control/reset'}


@pytest.mark.parametrize('name', ['original','current'])
@pytest.mark.parametrize('mode', ['full','cancel','moving','drift','stale','closed'])
def test_field_reset(monkeypatch,name,mode):
    c=candidate(name); preset=checked(c)
    clock=NS(t=1.,ticks=0,seq=0,q=c.start.copy())
    def sleep(dt):
        clock.t+=dt
        if abs(dt-.05)<1e-6: clock.ticks+=1
    clock.sleep=sleep; clock.monotonic=lambda:clock.t
    for mod in (motion,tianji_reset):monkeypatch.setattr(mod,'time',clock)
    class Client(FakeClient):
        def send_joint_target(self,targets):
            clock.q=np.array(targets['A']+targets['B']);self.commands.append(clock.q)
    def snap():
        clock.seq+=1
        return NS(connection_generation=1,arms={k:NS(frame_serial=1 if mode=='stale' and i else clock.seq,
            positions_rad=tuple(clock.q[i:i+7]),velocities_rad_s=(.01 if mode=='moving' else 0.,)*7)
            for k,i in [('left',0),('right',7)]},grippers={k:NS(position_raw=0 if mode=='closed' else 1000) for k in ('left','right')},
            gripper_is_usable=lambda side,age:True)
    if mode=='drift': clock.q[2]+=.02
    m=motion.MotionSession(snap,enabled=True,client_factory=Client,profiles=settings())
    job=NS(done=0,released=False,cancelled=lambda:mode=='cancel' and clock.ticks>=623)
    before=len(Client.instances)
    try:
        if mode not in ('full','cancel'):
            with pytest.raises((ValueError,RuntimeError,TimeoutError)):tianji_reset.reset_arms(m,snap,preset,job)
            assert len(Client.instances)==before
            return
        result=tianji_reset.reset_arms(m,snap,preset,job)
        events=Client.instances[-1].commands
        assert events[:2]==['connect','begin'] and events[-1]=='finish' and job.released
        q=np.stack(events[2:-1]);assert q.shape==(job.done+2,14)
        assert np.max(abs(np.degrees(np.diff(q,axis=0))))<.2
        if mode=='cancel':
            assert job.done==622 and result['stopped'] and result['cancelled']
        else:
            assert job.done==job.total==1880 and result['arrived']
            np.testing.assert_allclose(q[[1,621,1401,1881]],np.vstack([c.start,c.waypoints,c.target]),atol=1e-10)
    finally:m.close()

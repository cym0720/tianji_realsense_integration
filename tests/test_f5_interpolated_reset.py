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
    return c.plan(c.target, [[-3,3]]*14)


def test_fixed_route_only(tmp_path, monkeypatch):
    from shutil import copy
    from robot_integration.motion.f5_reset import load_candidate, CURRENT_ID
    monkeypatch.setattr('builtins.input', lambda *_: pytest.fail('interactive prompt'))
    c = candidate()
    assert checked(c)['f5_route_id'] == CURRENT_ID
    assert 'mapping_source' not in checked(c) and 'route_source' not in checked(c)
    for other in ('original', '../current'):
        with pytest.raises(ValueError): candidate(other)
    with pytest.raises(ValueError): c.plan(c.target+.01,[[-3,3]]*14)
    with pytest.raises(ValueError,match='身份'):
        load_candidate(CFG, 'current', 'wrong', F5_SHA256)
    copy(CFG/'f5-registers.yaml', tmp_path)
    p = tmp_path/'f5-reset-candidates.json'
    p.write_bytes((CFG/p.name).read_bytes()+b' ')
    with pytest.raises(ValueError,match='轨迹'):
        load_candidate(tmp_path, 'current', INI_HASH, F5_SHA256)


def test_default_route_argument(monkeypatch):
    from adapters.openrail import box600_field as field
    calls=[]
    monkeypatch.setattr(field, 'launch', lambda **kwargs: calls.append(kwargs))
    for args in ([],['current']):
        monkeypatch.setattr('sys.argv',['field','--reset-only',*args])
        field.main()
    assert calls==[dict(reset_candidate='current')]*2
    monkeypatch.setattr('sys.argv',['field','--reset-only','original'])
    with pytest.raises(SystemExit): field.main()


def test_no_overrides_for_fixed_path():
    from robot_integration.motion.f5_reset import verify_fixed_plan
    preset = checked(candidate())
    verify_fixed_plan(preset)
    for key in ('start_rad','target_rad','durations_s','start_tolerance_rad'):
        changed = list(preset[key])
        changed[0] += .001
        with pytest.raises(ValueError): verify_fixed_plan({**preset, key: changed})
    preset['waypoints_rad'][0][0] += .001
    with pytest.raises(ValueError): verify_fixed_plan(preset)


def test_reset_only_no_infer_or_policy():
    from adapters.openrail.box600_field import allowed_actions
    assert allowed_actions(checked(candidate()),False)=={
        '/api/client/observe/start','/api/client/stop','/api/client/control/reset'}


@pytest.mark.parametrize('mode', ['full','cancel','moving','drift','stale','closed'])
def test_field_reset(monkeypatch,mode):
    c=candidate(); preset=checked(c)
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

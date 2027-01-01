import hashlib
import io
import time
from types import SimpleNamespace

import numpy as np
import pytest

from adapters.openrail import box600_field as field, box600_scheduler_backend as backend, field_control
from test_box600_scheduler_backend import fixture


def test_rolling_profile_uses_live_axes_and_preserves_reset(monkeypatch):
    import configparser
    from robot_integration.motion import controller_profile as cp
    ini = configparser.ConfigParser()
    for n in range(14):
        ini[f'R.A{n//7}.L{n%7}.BASIC'] = dict(EncOffset='0', SensorOffset='0',
            LimitNeg='-90', LimitPos='90', VelMax='180', AccMax='450')
    buf=io.StringIO()
    ini.write(buf)
    raw=buf.getvalue().encode()
    monkeypatch.setattr(cp, 'INI_HASH', hashlib.sha256(raw).hexdigest())
    with pytest.raises(ValueError, match='identity'):
        field.field_contract(raw+b' ', rolling=True)
    profiles=field.field_contract(raw, rolling=True)['motion_profiles']
    assert profiles['reset'] == field.field_contract(raw)['motion_profiles']['reset']
    assert profiles['policy']['speed_deg_s'] == pytest.approx(np.degrees(1.))
    assert profiles['policy']['accel_deg_s2'] == pytest.approx(np.degrees(2.))
    np.testing.assert_allclose(profiles['policy']['rolling_limits_rad'], [[-np.pi/2,np.pi/2]]*14)
    # Reset still fits at 175 deg/s, but the rolling profile no longer does.
    slow=raw.replace(b'velmax = 180', b'velmax = 175', 1)
    monkeypatch.setattr(cp, 'INI_HASH', hashlib.sha256(slow).hexdigest())
    with pytest.raises(ValueError,match='controller envelope'):
        field.field_contract(slow, rolling=True)


def test_readonly_infer_is_separate_from_motion_permissions():
    assert field.allowed_actions(None, False) == {
        '/api/client/observe/start','/api/client/stop','/api/client/infer/start'}
    assert '/api/client/control/start' not in field.allowed_actions({'route': True},False)
    assert '/api/client/control/reset' not in field.allowed_actions(None,True)
    assert '/api/client/control/start' in field.allowed_actions(None,True)


def sample(tmp_path, monkeypatch):
    cfg, _ = fixture()
    cfg['joints']['source_order'] = list(reversed(range(14)))
    cfg['joints']['signs'][0] = -1
    (tmp_path/'checked-model-path').write_text(str(tmp_path))
    (tmp_path/'offline').mkdir()
    path = tmp_path/'offline/F5_002.npz'
    np.savez(path, state=[.1]+[0.]*13+[.08,.08], seed=200002000,
             rgb=np.zeros((3,360,640,3),dtype=np.uint8))
    monkeypatch.setattr(field_control, 'F5_SHA256', hashlib.sha256(path.read_bytes()).hexdigest(), raising=False)
    return cfg, path


def test_reference_transforms_model_to_robot_without_granting_motion(tmp_path, monkeypatch):
    cfg, path = sample(tmp_path, monkeypatch)
    target, route, policy = field_control.permissions(tmp_path,tmp_path,cfg,'ini')
    np.testing.assert_allclose(target,[0.]*13+[-.1])
    assert route is None and not policy
    path.write_bytes(b'changed')
    with pytest.raises(ValueError,match='F5'):
        field_control.permissions(tmp_path,tmp_path,cfg,'ini')


def test_formal_profile_uses_native_speed_and_no_prediction_threshold():
    import yaml
    profile = yaml.safe_load((field.CFG/'box600-f5-field.yaml').read_text())
    assert profile['controller']['speed'] == 1.0
    assert 'jump_rad' not in yaml.safe_load((field.CFG/'f5-registers.yaml').read_text())['joints']


def test_workspace_reset_target_is_unchanged():
    from robot_integration.motion.f5_reset import load_candidate
    from robot_integration.motion.reset_scene import settings
    previous = load_candidate(field.CFG, 'current', field.INI_HASH, field_control.F5_SHA256)
    np.testing.assert_array_equal(settings()['f5_target_rad'], previous.target)


def test_warmup_only_compiles_without_validation_record(monkeypatch):
    server = SimpleNamespace(stdin=io.BytesIO(),stdout=None)
    monkeypatch.setattr(field,'read_exact',lambda *_: bytes(3200))
    assert field.warmup(server) is None
    header, payload = server.stdin.getvalue().split(b'\n',1)
    assert header.startswith(b'F5 ') and len(payload)==64+3*360*640*3


@pytest.mark.parametrize('row,value,reject',[(1,.14,False),(9,.14,False),(10,.14,False),(49,.41,False),(49,1.1,True),(49,np.nan,True)])
def test_full_horizon_even_with_obsolete_window_and_physical_limits(monkeypatch,row,value,reject,capsys):
    cfg, obs = fixture()
    cfg['execution_steps']=10  # Stale documents must not truncate a live response.
    obs['readonly_evidence']['grippers'] = {s: {'position_raw':300} for s in ('left','right')}
    cfg['motion_profiles']={'policy': {'rolling_limits_rad':cfg['joints']['limits_rad']}}
    raw = np.tile(np.array([0]*14+[.02,.02],dtype='<f4'),(50,1))
    raw[row:,0]=value
    monkeypatch.setattr(backend,'read_exact',lambda *_:raw.tobytes())
    model = backend.Box600SchedulerBackend(cfg,SimpleNamespace(stdin=io.BytesIO(),stdout=None))
    obs['ref_timestamp']=time.monotonic_ns()
    if reject:
        with pytest.raises(ValueError): model.predict(obs,1.,1)
    else:
        pred=model.predict(obs,1.,1)
        published = []
        assert model.publish_if_current(pred, published.append)
        actions = published[0]['data']['pred_action']
        assert actions.shape == (50,16)
        np.testing.assert_array_equal(actions[:,:14],raw[:,:14])
        np.testing.assert_allclose(actions[:,14:],.3)
        assert 'joint_jump_flags' not in pred.checks
    assert 'raw_actions' not in capsys.readouterr().out

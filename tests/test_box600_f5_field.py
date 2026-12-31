import hashlib
import io
import time
from types import SimpleNamespace

import numpy as np
import pytest

from adapters.openrail import box600_field as field, box600_scheduler_backend as backend, field_control
from test_box600_scheduler_backend import fixture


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


def test_offline_warmup_has_no_action_return(tmp_path, monkeypatch):
    cfg, path = sample(tmp_path,monkeypatch)
    server = SimpleNamespace(stdin=io.BytesIO(),stdout=None)
    monkeypatch.setattr(field,'read_exact',lambda *_: bytes(3200))
    assert field.warmup(server,tmp_path) is None
    with np.load(path) as data:
        assert server.stdin.getvalue()==b'F5 200002000\n'+data['state'].astype('<f4').tobytes()+data['rgb'].tobytes()


@pytest.mark.parametrize('row,value,reject',[(9,.14,True),(10,.14,False),(49,1.1,True),(49,np.nan,True)])
def test_schedule_prefix_only_but_reject_physical_limits_anywhere(monkeypatch,row,value,reject):
    cfg, obs = fixture()
    cfg['execution_steps']=10
    raw = np.tile(np.array([0]*14+[.02,.02],dtype='<f4'),(50,1))
    raw[row:,0]=value
    monkeypatch.setattr(backend,'read_exact',lambda *_:raw.tobytes())
    model = backend.Box600SchedulerBackend(cfg,SimpleNamespace(stdin=io.BytesIO(),stdout=None))
    obs['ref_timestamp']=time.monotonic_ns()
    if reject:
        with pytest.raises(ValueError): model.predict(obs,1.,1)
    else:
        pred=model.predict(obs,1.,1)
        assert pred.response['data']['pred_action'].shape==(10,16)
        assert pred.checks['joint_jump_flags']==[[10,0]]
        np.testing.assert_equal(pred.raw_actions,raw)

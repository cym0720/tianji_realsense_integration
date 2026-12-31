import json
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from adapters.openrail.ora_ee import decode_targets, exchange_once
from robot_integration.body.tianji.ee_pose import EESolution


def config(**kw):
    return dict(dict(model_id='offline-test-contract', width=7, horizon=2, step_index=1,
                     position_unit='mm', mode='absolute', delta_axes=None, rotation='rotvec_rad',
                     scale=[2.,1,1,1,1,1,1], offset=[1.,0,0,0,0,0,0],
                     arms={'left':dict(indices=list(range(6)), frame='arm_base', tcp='flange')},
                     ignored_indices=[6]), **kw)


def test_chunk_absolute_and_normalization():
    raw = np.zeros((2,7)); raw[1,0] = 5
    assert decode_targets(raw, config())['left'].position_m == (.011, 0., 0.)
    with pytest.raises(ValueError, match='chunk shape'):
        decode_targets(raw[:1], config())
    with pytest.raises(ValueError, match='ignored'):
        decode_targets(raw, config(ignored_indices=[]))


def test_delta_cumulative_tool_axes():
    raw = np.zeros((2,7)); raw[:,0] = 499.5
    raw[0,5] = np.pi/2
    left = np.eye(4); left[:3,:3] = Rotation.from_euler('z', 90, degrees=True).as_matrix()
    cfg = config(mode='delta_cumulative', delta_axes='tcp')
    goal = decode_targets(raw, cfg, {'left':left})['left']
    np.testing.assert_allclose(goal.position_m, [-1, 1, 0], atol=1e-9)
    goal = decode_targets(raw, config(mode='delta_observation', delta_axes='reference'), {'left':left})['left']
    np.testing.assert_allclose(goal.position_m, [1, 0, 0], atol=1e-9)


@pytest.mark.parametrize('response_timestamp', [10, 99])
def test_request_correlates_and_only_solves(tmp_path, response_timestamp):
    calls = []
    obs = {'ref_timestamp': 10, 'obs.state':np.zeros(16), 'obs.velocity':np.zeros(14)}
    obs.update({'cam.'+s:np.zeros((480,640,3),np.uint8) for s in ('head','hand_left','hand_right')})
    def solve(stamp, goals):
        calls.append((stamp, tuple(goals)))
        return {'left':EESolution((0.,)*7, tuple(map(tuple,np.eye(4))), 0.,0.,.1)}
    proxy = SimpleNamespace(retrieve_observation=lambda:obs, solve_ee_pose=solve)
    meta = {}
    def send(payload, **kw):
        assert payload['ref_timestamp'] == 10 and 'cam.head' in payload['obs']
        meta.update(kw['meta']); return True
    def receive(**_):
        return dict(meta=meta, data=dict(type='vla_action', ref_timestamp=response_timestamp,
                                        pred_action=np.zeros((2,7))))
    transport = SimpleNamespace(sendMessage=send, recvMessage=receive)
    out = tmp_path/'result.json'
    if response_timestamp == 10:
        exchange_once(proxy, transport, config(), 'observe only', out, timeout_s=1)
        assert calls == [(10,('left',))]
        assert json.loads(out.read_text())['status'] == 'solved'
    else:
        with pytest.raises(ValueError, match='requested observation'):
            exchange_once(proxy, transport, config(), 'observe only', out, timeout_s=1)
        assert not calls
        assert json.loads(out.read_text())['status'] == 'rejected_or_incomplete'

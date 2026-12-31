import os
from types import SimpleNamespace

import numpy as np
import pytest

from robot_integration.body.tianji.ee_pose import EEPose, EEPoseInterface, MarvinKinematics
from robot_integration.information.robot import ArmState

NOW = 1_000_000_000
Q = np.deg2rad([21.8, -41, -4.74, -63.67, 10.15, 14.72, 7.68])


class Reader:
    age_ns = 0

    def get_health(self):
        return dict(connected=True, generation=1)

    def get_state(self, arm):
        return ArmState(arm, tuple(Q), (0.,)*7, 1, 1, 0, NOW-self.age_ns)


def test_vendor_roundtrip_both_arms():
    path = os.getenv('TIANJI_TEST_KINE_MODEL')
    if not path:
        pytest.skip('set TIANJI_TEST_KINE_MODEL and SDK PYTHONPATH to exercise libKine')
    model = MarvinKinematics(path)
    for side in ('left', 'right'):
        goal = model.fk(side, Q)
        q = model.ik(side, goal, Q)
        np.testing.assert_allclose(model.fk(side, q), goal, atol=1e-8)
        goal[0, 3] += 10
        with pytest.raises(ValueError, match='reachable'):
            model.ik(side, goal, Q)
        # Straight-arm model fixture: its FK differential loses rank.
        api = EEPoseInterface(Reader(), model, {a: [(-3., 3.)]*7 for a in ('A', 'B')})
        assert api._conditioning(side, np.zeros(7)) < .002


class Model:
    failure = None

    def fk(self, side, q):
        d = q - Q
        r = np.eye(4)
        r[:3, 3] = (d[:3] if self.failure != 'singular' else 0)
        for axis, angle in enumerate(d[3:6]):
            a, b = (axis+1)%3, (axis+2)%3
            turn = np.eye(4)
            c, s = np.cos(angle), np.sin(angle)
            turn[a, a] = turn[b, b] = c
            turn[a, b], turn[b, a] = -s, s
            r = r @ turn
        return r

    def ik(self, side, flange, seed):
        if side == 'right' and self.failure == 'right':
            raise ValueError('right unreachable')
        d = np.r_[flange[:3, 3], np.zeros(4)]
        if self.failure in ('limit', 'jump'):
            d[0] += 5 if self.failure == 'limit' else .2
        return seed + d


@pytest.fixture
def case():
    frames, tools, goals = {}, {}, {}
    for side, direction in [('left', 1), ('right', -1)]:
        f, t = np.eye(4), np.eye(4)
        f[:3, 3] = [direction*.2, .1, 0]
        t[:3, 3] = [0, .2, .1]
        frames[side], tools[side] = {'world': f}, {'probe': t}
        goals[side] = EEPose('world', 'probe', tuple(t[:3, 3]-f[:3, 3]), (0, 0, 0, 1))
    limits = {a: [(-3., 3.)]*7 for a in ('A', 'B')}
    reader, model = Reader(), Model()
    api = EEPoseInterface(reader, model, limits, frames=frames, tools=tools, clock_ns=lambda: NOW)
    config = SimpleNamespace(read_only=False, arms=('A', 'B'), joint_limits_rad=limits, control_port=5762)
    return api, reader, model, goals, config


def test_coordinate_conversion_and_residual(case):
    api, _, _, goals, _ = case
    result = api.solve_ee_pose(goals)
    for s, solution in result.items():
        np.testing.assert_allclose(solution.joints_rad, Q, atol=1e-9)
        assert solution.position_error_m < 1e-10
        assert solution.rotation_error_rad < 1e-10
        np.testing.assert_allclose(np.asarray(solution.fk_in_reference)[:3,3], goals[s].position_m)


@pytest.mark.parametrize('failure,match', [('right','unreachable'), ('singular','singularity'),
                                           ('limit','joint limits'), ('jump','discontinuous'), ('stale','stale')])
def test_invalid_batch_never_opens_command_transport(case, failure, match):
    api, reader, model, goals, cfg = case
    model.failure = failure
    if failure == 'stale':
        reader.age_ns = 200_000_000
    def forbidden(**_):
        pytest.fail('invalid Cartesian batch opened a command transport')
    with pytest.raises((ValueError, TimeoutError), match=match):
        api.move_ee_pose(goals, config=cfg, client_factory=forbidden)


def test_valid_batch_dispatches_only_existing_joint_chain(case, monkeypatch):
    from contextlib import nullcontext
    import robot_integration.body.tianji.ee_pose as module
    api, reader, _, goals, cfg = case
    sentinel = object()
    def playback(trajectory, config, robot, client):
        assert config is cfg and robot is reader and client is sentinel
        np.testing.assert_allclose(trajectory.positions_rad, [[Q, Q]], atol=1e-9)
        return 'playback returned'
    monkeypatch.setattr(module, 'play_on_controller', playback)
    assert api.move_ee_pose(goals, config=cfg, client_factory=lambda **_: nullcontext(sentinel)) == 'playback returned'

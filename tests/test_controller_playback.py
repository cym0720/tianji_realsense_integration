import numpy as np
import pytest

from robot_integration.body.tianji.controller_playback import build_playback
from robot_integration.body.tianji.trajectory import JointTrajectory


def test_complete_path_is_slowed_and_initial_transition_is_smooth():
    points = np.zeros((3, 2, 7))
    points[1, 0, 0] = .1
    points[2, 0, 0] = .2
    trajectory = JointTrajectory("example", np.array([0., .01, .02]), points)
    start = {"A": [0.] * 7, "B": [0.] * 7}
    times, output = build_playback(trajectory, start, max_speed_rad_s=.01, fps=30)
    assert times[0] == 0 and np.all(np.diff(times) > 0)
    assert times[-1] > 20
    for point in points:
        assert np.any(np.all(np.isclose(output, point), axis=(1, 2)))
    np.testing.assert_allclose(output[-1], points[-1])
    assert np.max(np.diff(times)) <= 1 / 30 + 1e-9
    velocity = np.diff(output, axis=0) / np.diff(times)[:, None, None]
    assert np.abs(velocity).max() <= .01


def test_invalid_feedback_fails_before_planning():
    trajectory = JointTrajectory("x", np.array([0.]), np.zeros((1, 2, 7)))
    with pytest.raises(ValueError):
        build_playback(trajectory, {"A": [0.] * 6, "B": [0.] * 7})

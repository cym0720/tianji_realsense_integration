import math
from types import SimpleNamespace
import pytest
from robot_integration.body.tianji.joint_exercise import build_targets, run_exercise


def test_targets_one_axis_at_a_time_and_choose_safe_direction():
    start = (0.0, 0.95, 0, 0, 0, 0, 0)
    limits = ((-1.0, 1.0),) * 7
    targets = build_targets(start, limits, 0.1)
    assert targets[0][0] == pytest.approx(0.1)
    assert targets[1][1] == pytest.approx(0.85)
    for i, t in enumerate(targets):
        assert all(t[j] == start[j] for j in range(7) if j != i)
    with pytest.raises(ValueError): build_targets(start, limits, math.radians(10.1))
    with pytest.raises(ValueError, match="clearance"): build_targets((0,)*7, ((-0.01,0.01),)*7, 0.1)


def test_abort_does_not_command_subsequent_joints():
    class Fake:
        config = SimpleNamespace(tolerance_rad=0.01)
        def __init__(self): self.moves=[]
        def get_state(self, arm): return SimpleNamespace(error_code=0, mode=1, positions_rad=(0,)*7, velocities_rad_s=(0,)*7)
        def prepare_position_mode(self, arm): pass
        def move_joints(self, arm, target):
            self.moves.append(target)
            raise TimeoutError("target not reached")
    driver = Fake()
    with pytest.raises(TimeoutError): run_exercise(driver, "A", ((-1,1),)*7, 0.03)
    assert len(driver.moves) == 1

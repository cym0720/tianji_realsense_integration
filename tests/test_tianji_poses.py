from dataclasses import replace
from types import SimpleNamespace

import pytest

from robot_integration.body.tianji.config import TianjiConfig
from robot_integration.body.tianji.pose_runner import execute_pose, main
from robot_integration.body.tianji.poses import JointPose, load_pose_library


def config(**kwargs):
    base = TianjiConfig(ip="192.168.1.190", read_only=False,
                        joint_limits_rad={a: ((-1.0, 1.0),) * 7 for a in ("A", "B")},
                        speed_percent=10, acceleration_percent=10)
    return replace(base, **kwargs)


class FakeDriver:
    instances = []
    fault_arm = None
    positions = (0.0,) * 7

    def __init__(self, cfg):
        self.calls = []
        self.__class__.instances.append(self)

    def __enter__(self):
        self.calls.append("connect")
        return self

    def __exit__(self, *args):
        self.calls.append("close")

    def get_state(self, arm):
        self.calls.append(("state", arm))
        return SimpleNamespace(error_code=int(arm == self.fault_arm), mode=1, positions_rad=self.positions)

    def prepare_position_mode(self, arm):
        self.calls.append(("prepare", arm))

    def move_arms(self, targets):
        self.calls.append(("move", targets))
        return {arm: SimpleNamespace(positions_rad=values) for arm, values in targets.items()}


@pytest.fixture(autouse=True)
def reset_fake():
    FakeDriver.instances.clear()
    FakeDriver.fault_arm = None
    FakeDriver.positions = (0.0,) * 7


def test_load_and_select_pose(tmp_path):
    p = tmp_path / "poses.yaml"
    p.write_text('units: rad\nposes:\n  ready:\n    arms:\n      A: [0, 0, 0, 0, 0, 0, 0]\n      B: [0.1, 0, 0, 0, 0, 0, 0]\n')
    pose = load_pose_library(p)["ready"]
    assert list(pose.select(("B",)).arms) == ["B"]
    with pytest.raises(ValueError):
        pose.select(("A", "A"))
    with pytest.raises(TypeError):
        pose.arms["A"] = ()


@pytest.mark.parametrize("content", [
    'units: deg\nposes: {}',
    'units: rad\nposes:\n  x: {arms: {A: [0]}}',
    'units: rad\nposes:\n  x: {arms: {A: [0, 0, 0, 0, 0, 0, .nan]}}',
    'units: rad\nposes: {}\nposes: {}',
])
def test_invalid_library(tmp_path, content):
    p = tmp_path / "poses.yaml"
    p.write_text(content)
    with pytest.raises(ValueError):
        load_pose_library(p)


def test_dual_and_single_use_existing_batch():
    pose = JointPose("test", {"A": [0.1] * 7, "B": [-0.1] * 7})
    result = execute_pose(pose, config(), 0.2, FakeDriver)
    assert set(result) == {"A", "B"}
    calls = FakeDriver.instances[-1].calls
    assert [c[0] for c in calls if isinstance(c, tuple)] == ["state", "state", "prepare", "prepare", "state", "state", "move"]
    assert set(calls[-2][1]) == {"A", "B"}
    assert calls[-1] == "close"
    execute_pose(pose.select(("B",)), config(), 0.2, FakeDriver)
    assert list(FakeDriver.instances[-1].calls[-2][1]) == ["B"]


def test_fail_before_connect_for_bad_config():
    pose = JointPose("x", {"A": [0.1] * 7})
    for cfg in (config(read_only=True), config(joint_limits_rad={}), config(speed_percent=None)):
        with pytest.raises((ValueError, PermissionError)):
            execute_pose(pose, cfg, 0.2, FakeDriver)
    with pytest.raises(ValueError):
        execute_pose(JointPose("x", {"A": [2] * 7}), config(), 0.2, FakeDriver)
    assert not FakeDriver.instances


def test_feedback_check_happens_before_any_write():
    pose = JointPose("x", {"A": [0.1] * 7, "B": [0.1] * 7})
    FakeDriver.fault_arm = "B"
    with pytest.raises(RuntimeError):
        execute_pose(pose, config(), 0.2, FakeDriver)
    assert FakeDriver.instances[-1].calls == ["connect", ("state", "A"), ("state", "B"), "close"]
    FakeDriver.fault_arm = None
    with pytest.raises(ValueError, match="max_step_rad"):
        execute_pose(pose, config(), 0.01, FakeDriver)
    assert not any(isinstance(c, tuple) and c[0] in ("prepare", "move") for c in FakeDriver.instances[-1].calls)


def test_cli_preview_does_not_connect(tmp_path, monkeypatch, capsys):
    poses = tmp_path / "poses.yaml"
    poses.write_text('units: rad\nposes:\n  x: {arms: {A: [0, 0, 0, 0, 0, 0, 0]}}\n')
    cfg = tmp_path / "robot.yaml"
    cfg.write_text('ip: 192.168.1.190\nread_only: true\n')
    monkeypatch.setattr("robot_integration.body.tianji.pose_runner.execute_pose", lambda *a: pytest.fail("connected"))
    assert main(["--poses", str(poses), "--config", str(cfg), "--pose", "x"]) == 0
    assert "Preview only" in capsys.readouterr().out

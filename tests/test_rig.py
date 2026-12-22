import gc
import logging
import weakref

import pytest

import robot_integration.rig as rig_module
from robot_integration.body.tianji.models import ArmState
from robot_integration.gripper.dh import GripperState
from robot_integration.rig import Rig


class FakeRobot:
    def __init__(self, log, mode=1, stale_arm=None):
        from types import SimpleNamespace
        self.log = log
        self.config = SimpleNamespace(arms=("A", "B"))
        self.mode = mode
        self.stale_arm = stale_arm
        self.connected = False

    def connect(self):
        self.log.append("robot.connect")
        self.connected = True

    def close(self):
        self.log.append("robot.close")
        self.connected = False

    def get_state(self, arm):
        self.log.append(f"robot.get_state.{arm}")
        if arm == self.stale_arm:
            raise TimeoutError(f"arm {arm} has no fresh feedback")
        return ArmState(arm, (0.0,) * 7, (0.0,) * 7, 1, self.mode, 0, 123)

    def get_health(self):
        return {"connected": self.connected}

    def prepare_position_mode(self, arm):
        self.log.append(f"robot.prepare.{arm}")

    def move_arms(self, targets, timeout_s=None):
        self.log.append(f"robot.move_arms.{sorted(targets)}")
        return {arm: ArmState(arm, (0.5,) * 7, (0.0,) * 7, 2, 1, 0, 456) for arm in targets}

    def soft_stop(self, arm=None):
        self.log.append(f"robot.soft_stop.{arm}")


class FakeGripper:
    def __init__(self, log, side, fail_connect=False, fail_read=False):
        self.log = log
        self.side = side
        self.fail_connect = fail_connect
        self.fail_read = fail_read

    def connect(self):
        self.log.append(f"{self.side}.connect")
        if self.fail_connect:
            raise RuntimeError(f"{self.side} transport failed")

    def close(self):
        self.log.append(f"{self.side}.close")

    def read_state(self):
        self.log.append(f"{self.side}.read")
        if self.fail_read:
            raise RuntimeError(f"{self.side} read failed")
        return GripperState(1000, 1, 1, 789)

    def set_position(self, position_raw):
        if not 0 <= position_raw <= 1000:
            raise ValueError("position out of range")
        self.log.append(f"{self.side}.set_position.{position_raw}")

    def initialize(self, mode=None):
        self.log.append(f"{self.side}.initialize.{mode}")

    def wait_for_initialization(self, timeout_s=10.0, poll_interval_s=0.05):
        self.log.append(f"{self.side}.wait_init")


class FakeCameras:
    def __init__(self, log):
        self.log = log

    def start(self):
        self.log.append("cameras.start")

    def close(self):
        self.log.append("cameras.close")

    def latest_frame(self, name):
        self.log.append(f"frame.{name}")
        return "FRAME"

    def latest_frameset(self):
        return None

    def get_health(self):
        return {"ok": True}


def make_rig(log, mode=1, cameras=False, read_only=True, stale_arm=None, fail_gripper=None):
    robot = FakeRobot(log, mode=mode, stale_arm=stale_arm)
    grippers = {side: FakeGripper(log, side, fail_connect=(side == fail_gripper))
                for side in ("left", "right")}
    cams = FakeCameras(log) if cameras else None
    return Rig(robot, grippers, cams, read_only=read_only)


def test_connect_and_close_dependency_order():
    log = []
    rig = make_rig(log, cameras=True)
    rig.connect()
    assert rig.connected
    assert log == ["robot.connect", "left.connect", "right.connect", "cameras.start"]
    rig.close()
    assert not rig.connected
    assert log[4:] == ["cameras.close", "left.close", "right.close", "robot.close"]
    rig.close()  # idempotent: no further component calls
    assert log == log[:8]


def test_close_before_connect_is_noop():
    log = []
    rig = make_rig(log)
    rig.close()
    assert log == []


def test_connect_rollback_on_partial_failure():
    log = []
    rig = make_rig(log, fail_gripper="right")
    with pytest.raises(RuntimeError, match="right transport failed"):
        rig.connect()
    assert not rig.connected
    assert log == ["robot.connect", "left.connect", "right.connect",
                   "left.close", "robot.close"]


def test_double_connect_rejected():
    log = []
    rig = make_rig(log)
    rig.connect()
    with pytest.raises(RuntimeError, match="already connected"):
        rig.connect()
    rig.close()


def test_context_manager_closes_on_exception():
    log = []
    with pytest.raises(ValueError):
        with make_rig(log, cameras=True) as rig:
            assert rig.connected
            raise ValueError("boom")
    assert log[-4:] == ["cameras.close", "left.close", "right.close", "robot.close"]


def test_move_rejected_in_read_only():
    log = []
    rig = make_rig(log, read_only=True)
    rig.connect()
    with pytest.raises(PermissionError):
        rig.move(grippers={"left": 950})
    assert not any(".set_position." in entry for entry in log)
    rig.close()


def test_move_requires_connected():
    log = []
    rig = make_rig(log, read_only=False)
    with pytest.raises(RuntimeError, match="not connected"):
        rig.move(grippers={"left": 950})


def test_move_order_prepare_grippers_then_arms():
    log = []
    rig = make_rig(log, mode=2, read_only=False)  # mode != 1 forces preparation
    rig.connect()
    result = rig.move(arms={"B": (0.1,) * 7}, grippers={"left": 950, "right": 900})
    assert log.index("robot.prepare.B") < log.index("left.set_position.950")
    assert log.index("left.set_position.950") < log.index("right.set_position.900")
    assert log.index("right.set_position.900") < log.index("robot.move_arms.['B']")
    assert set(result.arms) == {"B"}
    assert set(result.grippers) == {"left", "right"}
    assert result.grippers["left"].position_raw == 1000
    assert result.duration_s >= 0
    rig.close()


def test_move_gripper_only_skips_arm_preparation():
    log = []
    rig = make_rig(log, read_only=False)
    rig.connect()
    rig.move(grippers={"left": 500})
    assert not any(entry.startswith("robot.prepare") for entry in log)
    assert not any("move_arms" in entry for entry in log)
    rig.close()


@pytest.mark.parametrize("kwargs, message", [
    ({}, "targets are required"),
    ({"arms": {"Z": (0.0,) * 7}}, "not configured"),
    ({"arms": {"A": (0.0,) * 6}}, "seven joints"),
    ({"grippers": {"middle": 500}}, "unknown gripper"),
])
def test_move_argument_validation(kwargs, message):
    log = []
    rig = make_rig(log, read_only=False)
    rig.connect()
    with pytest.raises(ValueError, match=message):
        rig.move(**kwargs)
    rig.close()


def test_stop_allowed_in_read_only_but_requires_connection():
    log = []
    rig = make_rig(log, read_only=True)
    with pytest.raises(RuntimeError, match="not connected"):
        rig.stop()
    rig.connect()
    rig.stop()
    assert "robot.soft_stop.None" in log
    rig.close()


def test_initialize_grippers_sequential_and_gated():
    log = []
    rig = make_rig(log, read_only=True)
    rig.connect()
    with pytest.raises(PermissionError):
        rig.initialize_grippers()
    rig.close()

    log.clear()
    rig = make_rig(log, read_only=False)
    rig.connect()
    states = rig.initialize_grippers(mode="home", timeout_s=1.0)
    assert log.index("left.initialize.home") < log.index("left.wait_init")
    assert log.index("left.read") < log.index("right.initialize.home")
    assert set(states) == {"left", "right"}
    rig.close()


def test_status_reads_and_reports_stale_arm():
    log = []
    rig = make_rig(log, cameras=True, stale_arm="B")
    rig.connect()
    status = rig.get_whole_body_status()
    assert set(status.arms) == {"A"}
    assert "arm.B_error" in status.health
    assert status.health["connected"] is True
    assert status.health["cameras"] == {"ok": True}
    assert set(status.grippers) == {"left", "right"}
    assert status.read_only is True
    rig.close()


def test_status_isolates_failed_gripper_and_reports_health_error():
    log = []
    rig = make_rig(log)
    rig.grippers["left"].fail_read = True
    rig.connect()
    status = rig.get_whole_body_status()
    assert set(status.grippers) == {"right"}
    assert status.health["gripper.left_error"] == "left read failed"
    assert "right" not in status.health
    rig.close()


def test_joint_and_end_states():
    log = []
    rig = make_rig(log)
    rig.connect()
    assert set(rig.get_joint_states()) == {"A", "B"}
    end = rig.get_end_state()
    assert set(end) == {"left", "right"}
    assert end["left"].position_raw == 1000
    rig.close()


def test_camera_reads_require_cameras():
    log = []
    rig = make_rig(log)
    rig.connect()
    with pytest.raises(RuntimeError, match="cameras are not configured"):
        rig.get_latest_image("d435i")
    with pytest.raises(RuntimeError, match="observation requires cameras"):
        rig.get_observation()
    rig.close()

    rig = make_rig(log, cameras=True)
    rig.connect()
    assert rig.get_latest_image("d435i") == "FRAME"
    assert rig.get_latest_frameset() is None
    rig.close()


def test_get_observation_lazily_builds_sampler(monkeypatch):
    log = []
    created = []

    class FakeSampler:
        def __init__(self, robot, grippers, cameras):
            created.append((robot, grippers, cameras))

        def sample(self):
            return "OBS"

    monkeypatch.setattr(rig_module, "ObservationSampler", FakeSampler)
    rig = make_rig(log, cameras=True)
    rig.connect()
    assert rig.get_observation() == "OBS"
    assert rig.get_observation() == "OBS"
    assert len(created) == 1  # reused across calls
    rig.close()
    assert rig._sampler is None  # dropped on close


def test_gc_warns_when_connected_without_close(caplog):
    log = []
    with caplog.at_level(logging.WARNING, logger="robot_integration.rig"):
        rig = make_rig(log)
        rig.connect()
        ref = weakref.ref(rig)
        del rig
        gc.collect()
        assert ref() is None
    assert any("garbage collected without close" in record.getMessage()
               for record in caplog.records)


def test_no_gc_warning_after_close(caplog):
    log = []
    rig = make_rig(log)
    rig.connect()
    rig.close()
    with caplog.at_level(logging.WARNING, logger="robot_integration.rig"):
        ref = weakref.ref(rig)
        del rig
        gc.collect()
        assert ref() is None
    assert not any("garbage collected" in record.getMessage()
                   for record in caplog.records)


def test_create_wires_read_only_from_config(monkeypatch):
    created = {}

    class StubDriver:
        def __init__(self, config):
            created["driver"] = config

    def stub_gripper(read_only):
        def factory(robot, *, read_only=read_only):
            created[f"gripper_{read_only}"] = read_only
            return FakeGripper([], "stub")
        return factory

    class StubCameras:
        def __init__(self, settings):
            created["cameras"] = settings

    monkeypatch.setattr(rig_module, "TianjiDriver", StubDriver)
    monkeypatch.setattr(rig_module, "left_ag160",
                        lambda robot, *, read_only: (created.setdefault("left_ro", read_only), FakeGripper([], "left"))[1])
    monkeypatch.setattr(rig_module, "right_ag160",
                        lambda robot, *, read_only: (created.setdefault("right_ro", read_only), FakeGripper([], "right"))[1])
    monkeypatch.setattr(rig_module, "CameraManager", StubCameras)

    from robot_integration.body.tianji.config import TianjiConfig
    config = TianjiConfig(ip="192.168.1.190", read_only=False)
    rig = Rig.create(config, cameras_settings="SETTINGS")
    assert created["driver"] is config
    assert created["left_ro"] is False and created["right_ro"] is False
    assert rig.read_only is False
    assert rig.cameras == created["cameras"] or created["cameras"] == "SETTINGS"
    rig2 = Rig.create(config)
    assert rig2.cameras is None

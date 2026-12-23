import math
import time
import pytest
from robot_integration.body.tianji import TianjiConfig, TianjiDriver, load_tianji_config


class FakeSDK:
    def __init__(self):
        self.sequence = 0
        self.advance = True
        self.connected = False
        self.released = 0
        self.calls = []
        self.pending = []
        self.modes = [0, 0]
        self.errors = [0, 0]
        self.positions = [[0.0] * 7, [0.0] * 7]
        self.fail = None
    def connect(self, ip): self.connected = True; return True
    def release_robot(self): self.released += 1; self.connected = False; return True
    def subscribe(self, data):
        if self.advance: self.sequence += 1
        return {"states": [{"cur_state": self.modes[i], "err_code": self.errors[i]} for i in range(2)],
                "outputs": [{"frame_serial": self.sequence, "fb_joint_pos": self.positions[i][:], "fb_joint_vel": [10.0] * 7} for i in range(2)]}
    def clear_set(self): self.calls.append("clear"); self.pending = []; return True
    def set_vel_acc(self, arm, v, a): self.calls.append(("limits", arm, v, a)); self.pending.append(("limits", arm, v, a)); return self.fail != "limits"
    def set_state(self, arm, mode): self.calls.append(("mode", arm, mode)); self.pending.append(("mode", arm, mode)); return self.fail != "mode"
    def set_joint_cmd_pose(self, arm, pos): self.calls.append(("target", arm, pos)); self.pending.append(("target", arm, pos)); return self.fail != "target"
    def clear_error(self, arm): self.calls.append(("fault", arm)); self.pending.append(("fault", arm)); return True
    def soft_stop(self, arm): self.calls.append(("soft_stop", arm)); return self.fail != "soft"
    def send_cmd(self):
        self.calls.append("send")
        for command in self.pending:
            index = 0 if command[1] == "A" else 1
            if command[0] == "mode": self.modes[index] = command[2]
            if command[0] == "target": self.positions[index] = command[2]
            if command[0] == "fault": self.errors[index] = 0
        self.pending = []
        return self.fail != "send"


def config(**kwargs):
    values = {"arms": ("A", "B"), "poll_hz": 100, "connect_timeout_s": 0.3, "max_state_age_s": .2}
    values.update(kwargs)
    return TianjiConfig("127.0.0.1", **values)


@pytest.mark.parametrize("values", [
    {"control_port": 0}, {"control_port": True},
    {"playback_max_speed_deg_s": 0}, {"playback_max_speed_deg_s": 4.1},
    {"playback_max_speed_deg_s": float("nan")},
])
def test_invalid_playback_settings_are_rejected(values):
    with pytest.raises(ValueError):
        config(**values)


def test_connect_reads_state_in_radians_and_releases():
    sdk = FakeSDK(); sdk.positions[0][0] = 90
    driver = TianjiDriver(config(), lambda: (sdk, object()))
    with driver:
        state = driver.get_state("A")
        assert state.positions_rad[0] == pytest.approx(math.pi / 2)
        assert state.velocities_rad_s[0] == pytest.approx(math.radians(10))
        assert state.received_monotonic_ns > 0
        with pytest.raises(PermissionError): driver.prepare_position_mode("A")
    assert sdk.released == 1
    assert not any(x == "send" for x in sdk.calls)


def test_missing_or_frozen_feedback_releases_connection():
    sdk = FakeSDK(); sdk.advance = False
    driver = TianjiDriver(config(), lambda: (sdk, object()))
    with pytest.raises(TimeoutError, match="feedback"):
        driver.connect()
    assert sdk.released == 1


def test_position_mode_and_motion_batch_and_units():
    sdk = FakeSDK()
    limits = {"A": tuple((-math.pi, math.pi) for _ in range(7))}
    driver = TianjiDriver(config(read_only=False, joint_limits_rad=limits, speed_percent=10, acceleration_percent=15), lambda: (sdk, object()))
    with driver:
        driver.prepare_position_mode("A")
        target = (math.pi / 2,) + (0.0,) * 6
        reached = driver.move_joints("A", target, timeout_s=1)
        assert reached.positions_rad[0] == pytest.approx(math.pi / 2)
        assert sdk.calls == ["clear", ("limits", "A", 10, 15), "send", "clear", ("mode", "A", 1), "send", "clear", ("target", "A", [90.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), "send"]
        with pytest.raises(ValueError, match="limits"):
            driver.move_joints("A", (4.0,) * 7)
        with pytest.raises(ValueError, match="seven"):
            driver.move_joints("A", (1.0,))
    assert sdk.released == 1


def test_motion_requires_limits_and_fault_blocks_command():
    sdk = FakeSDK()
    driver = TianjiDriver(config(read_only=False), lambda: (sdk, object()))
    with driver:
        with pytest.raises(ValueError, match="limits"):
            driver.prepare_position_mode("A")
    assert "send" not in sdk.calls
    sdk = FakeSDK(); sdk.errors[0] = 9
    driver = TianjiDriver(config(read_only=False, joint_limits_rad={"A": ((-2.0, 2.0),) * 7}, speed_percent=10, acceleration_percent=10), lambda: (sdk, object()))
    with driver:
        with pytest.raises(RuntimeError, match="fault"):
            driver.prepare_position_mode("A")
        driver.clear_faults("A")
        deadline = time.monotonic() + .3
        while driver.get_state("A").error_code and time.monotonic() < deadline: time.sleep(.01)
        assert driver.get_state("A").error_code == 0


def test_set_failure_never_sends_partial_batch():
    sdk = FakeSDK(); sdk.fail = "limits"
    driver = TianjiDriver(config(read_only=False, joint_limits_rad={"A": ((-2.0, 2.0),) * 7}, speed_percent=10, acceleration_percent=10), lambda: (sdk, object()))
    with driver:
        with pytest.raises(RuntimeError, match="set_vel_acc"):
            driver.prepare_position_mode("A")
        assert sdk.calls[-1] == "clear"
        assert "send" not in sdk.calls


def test_yaml_configuration_read_only_by_default():
    cfg = load_tianji_config("configs/robots/tianji/robot.example.yaml")
    assert cfg.read_only and cfg.arms == ("A", "B") and not cfg.joint_limits_rad


def test_state_history_nearest_and_stale_rejection():
    sdk = FakeSDK()
    driver = TianjiDriver(config(state_buffer_size=4, max_state_age_s=.05), lambda: (sdk, object()))
    with driver:
        time.sleep(.06)
        state = driver.get_state("A")
        assert driver.get_state_nearest("A", state.received_monotonic_ns, 0) == state
        assert driver.get_state_nearest("A", state.received_monotonic_ns - 5_000_000_000, .1) is None
        assert len(driver._history["A"]) <= 4
        sdk.advance = False
        time.sleep(.08)
        with pytest.raises(TimeoutError, match="fresh"):
            driver.get_state("A")


def test_clear_fault_uses_feedback_not_void_return_value():
    sdk = FakeSDK(); sdk.errors[0] = 9
    # The real vendor clear-error functions have a void return type.
    def clear_no_return(arm):
        sdk.pending.append(("fault", arm))
        return None
    sdk.clear_error = clear_no_return
    driver = TianjiDriver(config(read_only=False), lambda: (sdk, object()))
    with driver:
        assert driver.clear_faults("A", timeout_s=.5).error_code == 0


def test_motion_timeout_if_target_not_reached():
    sdk = FakeSDK()
    original_send = sdk.send_cmd
    def send_without_motion():
        sdk.pending = [item for item in sdk.pending if item[0] != "target"]
        return original_send()
    sdk.send_cmd = send_without_motion
    driver = TianjiDriver(config(read_only=False, joint_limits_rad={"A": ((-2.0, 2.0),) * 7}, speed_percent=10, acceleration_percent=10), lambda: (sdk, object()))
    with driver:
        driver.prepare_position_mode("A")
        with pytest.raises(TimeoutError, match="not reached"):
            driver.move_joints("A", (1.0,) * 7, timeout_s=.06)


def test_both_arms_targets_are_sent_in_one_batch():
    sdk = FakeSDK()
    limits = {arm: ((-2.0, 2.0),) * 7 for arm in ("A", "B")}
    driver = TianjiDriver(config(read_only=False, joint_limits_rad=limits, speed_percent=10, acceleration_percent=10), lambda: (sdk, object()))
    with driver:
        driver.prepare_position_mode("A")
        driver.prepare_position_mode("B")
        before = len(sdk.calls)
        out = driver.move_arms({"A": (0.5,) * 7, "B": (-0.5,) * 7}, timeout_s=1)
        calls = sdk.calls[before:]
        assert calls[0] == "clear" and calls[-1] == "send"
        assert calls[1][0:2] == ("target", "A") and calls[2][0:2] == ("target", "B")
        assert len(calls) == 4 and set(out) == {"A", "B"}
        before = len(sdk.calls)
        with pytest.raises(ValueError, match="limits"):
            driver.move_arms({"A": (0.5,) * 7, "B": (3.0,) * 7})
        assert len(sdk.calls) == before


def test_send_joint_targets_sends_both_arms_once_without_waiting():
    sdk = FakeSDK()
    limits = {arm: ((-2.0, 2.0),) * 7 for arm in ("A", "B")}
    driver = TianjiDriver(config(read_only=False, joint_limits_rad=limits, speed_percent=10, acceleration_percent=10), lambda: (sdk, object()))
    with driver:
        driver.prepare_position_mode("A")
        driver.prepare_position_mode("B")
        before = len(sdk.calls)
        driver.send_joint_targets({"A": (0.5,) * 7, "B": (-0.5,) * 7})
        calls = sdk.calls[before:]
        assert calls == ["clear", ("target", "A", [math.degrees(.5)] * 7),
                         ("target", "B", [math.degrees(-.5)] * 7), "send"]


def test_send_joint_targets_validates_all_arms_before_sending():
    sdk = FakeSDK()
    limits = {arm: ((-2.0, 2.0),) * 7 for arm in ("A", "B")}
    driver = TianjiDriver(config(read_only=False, joint_limits_rad=limits, speed_percent=10, acceleration_percent=10), lambda: (sdk, object()))
    with driver:
        driver.prepare_position_mode("A")
        driver.prepare_position_mode("B")
        before = len(sdk.calls)
        with pytest.raises(ValueError, match="limits"):
            driver.send_joint_targets({"A": (.5,) * 7, "B": (3.0,) * 7})
        assert len(sdk.calls) == before
        with pytest.raises(ValueError, match="seven"):
            driver.send_joint_targets({"A": (.5,) * 6})
        assert len(sdk.calls) == before


def test_send_joint_targets_rejects_read_only_stale_and_non_position_states():
    sdk = FakeSDK()
    limits = {"A": ((-2.0, 2.0),) * 7}
    driver = TianjiDriver(config(read_only=True, joint_limits_rad=limits, speed_percent=10, acceleration_percent=10), lambda: (sdk, object()))
    with driver:
        with pytest.raises(PermissionError, match="read-only"):
            driver.send_joint_targets({"A": (.5,) * 7})
        assert "send" not in sdk.calls

    sdk = FakeSDK()
    driver = TianjiDriver(config(read_only=False, joint_limits_rad=limits, speed_percent=10, acceleration_percent=10, max_state_age_s=.03), lambda: (sdk, object()))
    with driver:
        sdk.advance = False
        time.sleep(.05)
        with pytest.raises(TimeoutError, match="fresh"):
            driver.send_joint_targets({"A": (.5,) * 7})
        assert "send" not in sdk.calls

    sdk = FakeSDK()
    driver = TianjiDriver(config(read_only=False, joint_limits_rad=limits, speed_percent=10, acceleration_percent=10), lambda: (sdk, object()))
    with driver:
        with pytest.raises(RuntimeError, match="position mode"):
            driver.send_joint_targets({"A": (.5,) * 7})
        assert "send" not in sdk.calls


@pytest.mark.parametrize("failure, message", [("target", "set_joint_cmd_pose"), ("send", "outcome is unknown")])
def test_send_joint_targets_reports_sdk_failures(failure, message):
    sdk = FakeSDK()
    driver = TianjiDriver(config(read_only=False, joint_limits_rad={"A": ((-2.0, 2.0),) * 7}, speed_percent=10, acceleration_percent=10), lambda: (sdk, object()))
    with driver:
        driver.prepare_position_mode("A")
        sends_before = sdk.calls.count("send")
        sdk.fail = failure
        with pytest.raises(RuntimeError, match=message):
            driver.send_joint_targets({"A": (.5,) * 7})
        if failure == "target":
            assert sdk.calls.count("send") == sends_before
        else:
            assert sdk.calls[-1] == "send"


def test_diagnostics_forces_read_only_and_releases():
    from types import SimpleNamespace
    from robot_integration.body.tianji.diagnostics import check_sdk
    created = []
    class DiagnosticDriver:
        def __init__(self, cfg): self.cfg, self.n, self.closed = cfg, 0, False; created.append(self)
        def __enter__(self): return self
        def __exit__(self, *args): self.closed = True
        def get_state(self, arm):
            self.n += 1
            return SimpleNamespace(frame_serial=self.n, positions_rad=(0.,) * 7, velocities_rad_s=(0.,) * 7,
                                   mode=0, error_code=0, received_monotonic_ns=time.monotonic_ns())
        def get_health(self): return {"connected": True}
    result = check_sdk(config(read_only=False), duration_s=.01, driver_factory=DiagnosticDriver)
    assert created[0].cfg.read_only and created[0].closed
    assert result["read_only"] and all(s["frame_advanced"] for s in result["arms"].values())


def test_diagnostics_releases_when_feedback_does_not_advance():
    from types import SimpleNamespace
    from robot_integration.body.tianji.diagnostics import check_sdk
    created = []
    class DiagnosticDriver:
        def __init__(self, cfg): self.closed = False; created.append(self)
        def __enter__(self): return self
        def __exit__(self, *args): self.closed = True
        def get_state(self, arm):
            return SimpleNamespace(frame_serial=1, positions_rad=(0.,) * 7, velocities_rad_s=(0.,) * 7,
                                   mode=0, error_code=0, received_monotonic_ns=time.monotonic_ns())
        def get_health(self): return {}
    with pytest.raises(TimeoutError, match="did not advance"):
        check_sdk(config(), duration_s=.01, driver_factory=DiagnosticDriver)
    assert created[0].closed


def test_network_preflight_reports_failure(monkeypatch):
    from robot_integration.body.tianji import diagnostics
    def fail(*args, **kwargs): raise OSError("unreachable")
    monkeypatch.setattr(diagnostics.socket, "create_connection", fail)
    result = diagnostics.check_ssh_port("192.168.1.190")
    assert not result["reachable"] and result["ssh_port"] == 22


def test_batch_retries_only_busy_clear_before_sending():
    sdk = FakeSDK()
    original = sdk.clear_set
    remaining = [2]
    def busy_then_ready():
        if remaining[0]:
            remaining[0] -= 1
            sdk.calls.append('busy')
            return False
        return original()
    sdk.clear_set = busy_then_ready
    driver = TianjiDriver(config(read_only=False, joint_limits_rad={"A": ((-2.0, 2.0),)*7}, speed_percent=5, acceleration_percent=5), lambda: (sdk, object()))
    with driver:
        driver.prepare_position_mode('A')
    assert sdk.calls[:4] == ['busy', 'busy', 'clear', ('limits','A',5,5)]
    assert sdk.calls.count('send') == 2


def test_soft_stop_allowed_in_read_only_and_maps_arms():
    sdk = FakeSDK()
    driver = TianjiDriver(config(), lambda: (sdk, object()))
    with driver:
        driver.soft_stop()
        assert sdk.calls[-1] == ("soft_stop", "AB")  # both arms in one command
        driver.soft_stop("A")
        assert sdk.calls[-1] == ("soft_stop", "A")
        with pytest.raises(ValueError, match="not configured"):
            driver.soft_stop("Z")
    # not batched: no clear/send around the emergency command
    assert "send" not in sdk.calls


def test_soft_stop_single_arm_config_and_rejection():
    sdk = FakeSDK()
    driver = TianjiDriver(config(arms=("A",)), lambda: (sdk, object()))
    with driver:
        driver.soft_stop()
        assert sdk.calls[-1] == ("soft_stop", "A")

    sdk = FakeSDK()
    sdk.fail = "soft"
    driver = TianjiDriver(config(), lambda: (sdk, object()))
    with driver:
        with pytest.raises(RuntimeError, match="rejected soft stop"):
            driver.soft_stop()


def test_servo_error_query_uses_c_long_and_checks_status():
    import ctypes
    class ParamFunction:
        def __init__(self): self.names=[]; self.failure=False
        def __call__(self, name, out):
            key = name.value.decode('ascii')
            self.names.append(key)
            ctypes.cast(out, ctypes.POINTER(ctypes.c_long))[0] = 0
            return 3 if self.failure else 0
    sdk=FakeSDK()
    fn=ParamFunction()
    sdk.robot=type('LowLevel', (), {'OnGetIntPara': fn})()
    driver=TianjiDriver(config(), lambda: (sdk, object()))
    with driver:
        assert driver.get_servo_errors('B') == (0,)*7
        assert fn.names == [f'SERVO1ERR{i}' for i in range(7)]
        assert fn.argtypes == [ctypes.c_char_p, ctypes.POINTER(ctypes.c_long)]
        fn.failure=True
        with pytest.raises(RuntimeError, match='servo query'):
            driver.get_servo_errors('B')


def test_failed_sdk_release_is_reported_and_not_retried():
    sdk = FakeSDK()
    def failed_release():
        sdk.released += 1
        return False
    sdk.release_robot = failed_release
    driver = TianjiDriver(config(), lambda: (sdk, object()))
    driver.connect()
    with pytest.raises(RuntimeError, match="release failed"):
        driver.close()
    with pytest.raises(RuntimeError, match="previously failed"):
        driver.close()
    assert sdk.released == 1

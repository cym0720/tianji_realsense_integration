import subprocess
import time

import pytest

from robot_integration.camera.backends.realsense import CameraWedgeError
from robot_integration.camera.manager import CameraManager
from robot_integration.camera.recovery import (
    RecoveryError,
    list_realsense_busids,
    recover,
    reset_busids,
    wait_for_serials,
)
from robot_integration.information.camera import Frame
from robot_integration.parameters.camera import CameraConfig, Settings, load_settings

USBIPD_LIST = """\
Connected:
BUSID  VID:PID    DEVICE                                                       STATE
1-7    2b7e:b685  USB2.0 HD UVC WebCam                                          Shared
4-1    8086:0b5b  Intel(R) RealSense(TM) Depth Camera 405  Depth                Attached
4-3    8086:0b5b  Intel(R) RealSense(TM) Depth Camera 405  Depth                Attached
4-4    8086:0b3a  Intel(R) RealSense(TM) Depth Camera 435i Depth, Intel(R) ...  Attached
"""


def completed(returncode=0, stdout="", stderr=""):
    return subprocess.CompletedProcess(["usbipd"], returncode, stdout, stderr)


def make_run(responses=None):
    calls = []

    def run(args, timeout_s=30):
        calls.append(list(args))
        if responses:
            return responses(args)
        return completed(stdout=USBIPD_LIST if args == ["list"] else "")

    run.calls = calls
    return run


def test_list_realsense_busids_parses_usbipd_output():
    run = make_run()
    assert list_realsense_busids(run=run) == ["4-1", "4-3", "4-4"]
    assert run.calls == [["list"]]


def test_list_realsense_busids_propagates_failure():
    with pytest.raises(RecoveryError, match="usbipd list failed"):
        list_realsense_busids(run=lambda args: completed(returncode=1, stderr="boom"))


def test_reset_busids_detaches_all_before_attaching():
    run = make_run()
    reset_busids(["4-1", "4-3"], run=run, settle_s=0, sleep=lambda s: None)
    assert run.calls == [["detach", "--busid", "4-1"], ["detach", "--busid", "4-3"],
                         ["attach", "--busid", "4-1", "--wsl"], ["attach", "--busid", "4-3", "--wsl"]]


def test_reset_busids_reports_attach_failure():
    def run(args):
        if args[0] == "attach":
            return completed(returncode=1, stderr="nope")
        return completed()
    with pytest.raises(RecoveryError, match="attach 4-1 failed"):
        reset_busids(["4-1"], run=run, settle_s=0, sleep=lambda s: None)


def test_reset_busids_requires_targets():
    with pytest.raises(RecoveryError, match="no RealSense busids"):
        reset_busids([], run=make_run(), sleep=lambda s: None)


def test_wait_for_serials_converges():
    snapshots = [{"a"}, {"a", "b"}]
    sleeps = []
    missing = wait_for_serials(["a", "b"], timeout_s=5,
                               query=lambda: snapshots.pop(0) if snapshots else {"a", "b"},
                               sleep=sleeps.append)
    assert missing == set()
    assert sleeps == [0.5]


def test_wait_for_serials_times_out_with_missing():
    missing = wait_for_serials(["gone"], timeout_s=0.01, query=lambda: set(), sleep=lambda s: None)
    assert missing == {"gone"}


def test_recover_resets_and_waits(monkeypatch):
    run = make_run()
    queries = iter([{"a"}, {"a"}, {"a"}])
    recover(["a"], run=run, query=lambda: next(queries), sleep=lambda s: None)
    assert [c[0] for c in run.calls if c[0] in ("detach", "attach")] == [
        "detach", "detach", "detach", "attach", "attach", "attach"]


def test_recover_raises_when_serials_do_not_return():
    run = make_run()
    with pytest.raises(RecoveryError, match="did not re-enumerate"):
        recover(["a"], run=run, query=lambda: set(), sleep=lambda s: None)


def frame(name, ts, number=1):
    import numpy as np
    return Frame(name, np.zeros((2, 2, 3), dtype=np.uint8), number, float(number), "hardware_clock", ts, 1)


class WedgingBackend:
    """Opens once with EIO, then behaves normally; records close() calls."""
    wedge_on_first_open = True
    opens = 0
    closes = 0

    def __init__(self, cfg):
        self.cfg = cfg

    def open(self):
        type(self).opens += 1
        if type(self).wedge_on_first_open and type(self).opens == 1:
            raise CameraWedgeError("Camera a: failed ... xioctl(VIDIOC_S_FMT) failed, errno=5")

    def close(self):
        type(self).closes += 1

    def read(self, timeout_s):
        time.sleep(0.005)
        return frame(self.cfg.name, time.monotonic_ns(), self.opens)


def reset_backend_state():
    WedgingBackend.wedge_on_first_open = True
    WedgingBackend.opens = 0
    WedgingBackend.closes = 0


def test_manager_recovers_wedge_when_enabled(monkeypatch):
    from robot_integration.camera import manager as manager_module
    reset_backend_state()
    recovered = []
    monkeypatch.setattr(manager_module, "recover", lambda serials: recovered.append(list(serials)))
    configs = (CameraConfig("a", "serial-a", 2, 2, 30),)
    manager = CameraManager(Settings(configs, "a", usb_recovery=True), WedgingBackend)
    manager.start()
    try:
        assert recovered == [["serial-a"]]
        assert manager.wait_until_ready(1)
        assert all(h.connected for h in manager.get_health().values())
    finally:
        manager.stop()
    assert WedgingBackend.opens == 2   # first open wedged, second after recovery
    assert WedgingBackend.closes == 2  # stop() before recovery, stop() at the end


def test_manager_raises_wedge_when_recovery_disabled(monkeypatch):
    from robot_integration.camera import manager as manager_module
    reset_backend_state()
    recovered = []
    monkeypatch.setattr(manager_module, "recover", lambda serials: recovered.append(list(serials)))
    configs = (CameraConfig("a", "serial-a", 2, 2, 30),)
    manager = CameraManager(Settings(configs, "a"), WedgingBackend)
    with pytest.raises(CameraWedgeError, match="errno=5"):
        manager.start()
    assert recovered == []
    assert WedgingBackend.closes == 1  # cleaned up despite the failure


def test_load_settings_usb_recovery(tmp_path):
    path = tmp_path / "cameras.yaml"
    path.write_text(
        "devices:\n- name: a\n  serial: '123'\n"
        "sync:\n  reference: a\n  usb_recovery: true\n"
        "profiles:\n  color:\n    defaults: {width: 2, height: 2, fps: 30}\n",
        encoding="utf-8",
    )
    assert load_settings(path, profile="color").usb_recovery is True

    path.write_text(path.read_text(encoding="utf-8").replace("true", "'yes'"), encoding="utf-8")
    with pytest.raises(ValueError, match="usb_recovery"):
        load_settings(path, profile="color")

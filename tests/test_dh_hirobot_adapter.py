import time
import os
import pty
import select
import threading
from types import SimpleNamespace
import pytest

pytest.importorskip('hirobot')
from adapters.hirobot import dh_gripper
from hirobot.devices.end_effector import get_end_effector


class FakeGripper:
    def __init__(self, cfg): self.config = cfg; self.calls = []
    def connect(self): self.calls.append('connect')
    def close(self): self.calls.append('close')
    def read_state(self):
        self.calls.append('read')
        return SimpleNamespace(position_raw=500, initialization_state=1, grasp_state=2,
                               received_monotonic_ns=time.monotonic_ns())


def test_registered_read_only_adapter_lifecycle(monkeypatch):
    monkeypatch.setattr(dh_gripper, 'DHGripper', FakeGripper)
    assert get_end_effector('dh_modbus_readonly') is dh_gripper.DHReadOnlyGripper
    adapter=dh_gripper.DHReadOnlyGripper('left', [], 'AG95_MB', '/dev/example', 1, 115200, 100, 900)
    adapter.connect()
    state=adapter.get_state()
    assert state.opening == 0.5 and state.extra['grasp_state'] == 2 and state.stamp.seq >= 1
    assert adapter._gripper.calls[:2] == ['connect', 'read']
    with pytest.raises(PermissionError): adapter.command_opening(0.5)
    adapter.disconnect()
    assert adapter._gripper.calls[-1] == 'close'
    with pytest.raises(RuntimeError): adapter.get_state()


def test_read_only_cannot_be_disabled():
    with pytest.raises(ValueError, match='read-only'):
        dh_gripper.DHReadOnlyGripper('left', [], 'AG95_MB', '/dev/example', 1, 115200, 100, 900, read_only=False)


def test_hirobot_adapter_through_real_serial_pty():
    pytest.importorskip('serial')
    from robot_integration.gripper.dh.modbus import crc16, frame

    master, slave = pty.openpty()
    stop = threading.Event()
    requests, errors = [], []
    values = {0x0200: 1, 0x0201: 2, 0x0202: 500}

    def device():
        pending = bytearray()
        try:
            while not stop.is_set():
                if not select.select([master], [], [], 0.05)[0]:
                    continue
                pending.extend(os.read(master, 256))
                while len(pending) >= 8:
                    req = bytes(pending[:8])
                    del pending[:8]
                    assert crc16(req[:-2]) == int.from_bytes(req[-2:], 'little')
                    assert req[:2] == b'\x07\x03' and req[4:6] == b'\x00\x01'
                    requests.append(req)
                    register = int.from_bytes(req[2:4], 'big')
                    response = frame(b'\x07\x03\x02' + values[register].to_bytes(2, 'big'))
                    os.write(master, response[:2])
                    os.write(master, response[2:])
        except BaseException as exc:
            if not stop.is_set():
                errors.append(exc)

    adapter = dh_gripper.DHReadOnlyGripper('left', [], 'AG95_MB', os.ttyname(slave),
                                          7, 115200, 100, 900, timeout_s=0.3,
                                          poll_hz=20, stale_s=1)
    thread = threading.Thread(target=device, daemon=True)
    try:
        thread.start()
        adapter.connect()
        initial = adapter.get_state()
        assert initial.opening == 0.5 and initial.extra['grasp_state'] == 2
        values[0x0202] = 700
        deadline = time.monotonic() + 1
        while adapter.get_state().opening != 0.75 and time.monotonic() < deadline:
            time.sleep(0.01)
        updated = adapter.get_state()
        assert updated.opening == 0.75 and updated.stamp.seq > initial.stamp.seq
        with pytest.raises(PermissionError):
            adapter.command_opening(0.5)
        adapter.disconnect()
        assert len(requests) >= 6 and all(req[1] == 3 for req in requests)
    finally:
        adapter.disconnect()
        stop.set()
        thread.join(timeout=1)
        os.close(master)
        os.close(slave)
    assert not errors and not thread.is_alive()

from dataclasses import replace
import pytest
from robot_integration.gripper.dh import DHGripper, DHGripperConfig
from robot_integration.gripper.dh.modbus import ModbusError, ModbusRTU, crc16, frame


def config(**kwargs):
    return DHGripperConfig(**{**dict(model="AG95_MB", port="/dev/example", slave_id=1, baudrate=115200), **kwargs})


class FakeSerial:
    def __init__(self, **kwargs):
        self.responses = bytearray()
        self.requests = []
        self.closed = False
    def write(self, payload):
        self.requests.append(bytes(payload))
        return len(payload)
    def read(self, size):
        data = bytes(self.responses[:size])
        del self.responses[:size]
        return data
    def flush(self): pass
    def reset_input_buffer(self): self.responses.clear()
    def close(self): self.closed = True


def test_read_frame_and_crc():
    assert crc16(bytes.fromhex("01030000000a")) == 0xCDC5
    con = config()
    rt = ModbusRTU(con, FakeSerial)
    rt.open()
    rt._serial.responses.extend(frame(bytes.fromhex("0103020123")))
    assert rt.read_register(0x0200) == 0x123
    assert rt._serial.requests == [frame(bytes.fromhex("010302000001"))]
    rt.close()


def test_invalid_crc_and_timeout_invalidate_connection():
    rt = ModbusRTU(config(), FakeSerial)
    rt.open()
    rt._serial.responses.extend(bytes.fromhex("01030201230000"))
    with pytest.raises(ModbusError, match="CRC"):
        rt.read_register(0x0200)
    with pytest.raises(RuntimeError, match="reconnect"):
        rt.read_register(0x0200)
    rt.close()
    rt.open()
    with pytest.raises(TimeoutError):
        rt.read_register(0x0200)
    with pytest.raises(RuntimeError, match="reconnect"):
        rt.read_register(0x0200)
    rt.close()


def test_write_requires_matching_ack_and_does_not_retry():
    rt = ModbusRTU(config(read_only=False), FakeSerial)
    rt.open()
    request = frame(bytes.fromhex("010601030258"))
    rt._serial.responses.extend(request)
    rt.write_register(0x0103, 600)
    rt._serial.responses.extend(frame(bytes.fromhex("010601030259")))
    with pytest.raises(ModbusError, match="acknowledgement"):
        rt.write_register(0x0103, 600)
    assert len(rt._serial.requests) == 2
    rt.close()


class MemoryTransport:
    def __init__(self): self.calls = []
    def open(self): self.calls.append("open")
    def close(self): self.calls.append("close")
    def read_register(self, address): return {0x200:1, 0x201:2, 0x202:500}[address]
    def write_register(self, address, value): self.calls.append((address, value))


def test_driver_is_read_only_and_does_not_initialize_on_connect():
    bus = MemoryTransport()
    driver = DHGripper(config(), bus)
    with driver:
        assert driver.read_state().position_raw == 500
        with pytest.raises(PermissionError): driver.initialize()
        with pytest.raises(PermissionError): driver.set_position(500)
    assert bus.calls == ["open", "close"]


def test_transport_read_only_refuses_writes_directly():
    rt = ModbusRTU(config(), FakeSerial)
    rt.open()
    with pytest.raises(PermissionError):
        rt.write_register(0x0103, 300)
    assert rt._serial.requests == []
    rt.close()


def test_model_bounds_and_operations():
    with pytest.raises(ValueError, match="model"): config(model="DH3")
    writable = replace(config(), read_only=False, force_range=(20,100), speed_range=(10,100))
    bus = MemoryTransport(); driver = DHGripper(writable, bus)
    driver.initialize(); driver.set_position(250); driver.set_force(20); driver.set_speed(10)
    assert bus.calls == [(0x100,0xA5),(0x103,250),(0x101,20),(0x104,10)]
    with pytest.raises(ValueError): driver.set_position(1001)
    with pytest.raises(ValueError): driver.set_force(19)


def test_ag_initialization_and_control_follow_manual():
    cfg = config(model='AG-160-95', read_only=False, force_range=(20, 100))
    class InitializingTransport(MemoryTransport):
        def __init__(self):
            super().__init__()
            self.states = iter([2, 1, 2, 1, 1, 1])
        def read_register(self, address):
            assert address == 0x0200
            return next(self.states)
    bus = InitializingTransport()
    driver = DHGripper(cfg, bus)
    driver.initialize()
    with pytest.raises(RuntimeError, match='pending'): driver.set_position(500)
    driver.wait_for_initialization(poll_interval_s=0.001)
    driver.initialize('calibrate')
    driver.wait_for_initialization(poll_interval_s=0.001)
    driver.set_position(500)
    driver.set_force(20)
    assert bus.calls == [(0x100, 1), (0x100, 0xA5), (0x103, 500), (0x101, 20)]
    with pytest.raises(NotImplementedError): driver.set_speed(10)
    with pytest.raises(ValueError): config(model='AG-160-95', force_range=(0, 100))
    with pytest.raises(ValueError): config(model='AG-105-145', speed_range=(1, 100))


@pytest.mark.parametrize('initialization_state', [0, 2, 9])
def test_ag_rejects_motion_until_initialized(initialization_state):
    class UnreadyTransport(MemoryTransport):
        def read_register(self, address):
            assert address == 0x0200
            return initialization_state
    bus = UnreadyTransport()
    driver = DHGripper(config(model='AG-105-145', read_only=False, force_range=(20,100)), bus)
    with pytest.raises(RuntimeError, match='not initialized'): driver.set_position(500)
    with pytest.raises(RuntimeError, match='not initialized'): driver.set_force(20)
    assert bus.calls == []


def test_ag_requires_observed_initialization_transition():
    bus = MemoryTransport()  # Always reports 1; this may be the old state.
    driver = DHGripper(config(model='AG-160-95', read_only=False), bus)
    driver.initialize()
    with pytest.raises(TimeoutError):
        driver.wait_for_initialization(timeout_s=0.01, poll_interval_s=0.002)
    with pytest.raises(RuntimeError, match='pending'):
        driver.set_position(500)
    assert bus.calls == [(0x100, 1)]


def test_opening_adapter_uses_explicit_calibration():
    from robot_integration.gripper.dh.opening import OpeningAdapter, OpeningCalibration
    bus = MemoryTransport()
    adapter = OpeningAdapter(DHGripper(replace(config(), read_only=False), bus), OpeningCalibration(closed_raw=100, open_raw=900))
    assert adapter.get_opening()[0] == 0.5
    adapter.command_opening(0.25)
    assert bus.calls == [(0x103,300)]
    assert OpeningCalibration(900,100).to_raw(0.25) == 700
    with pytest.raises(ValueError): OpeningCalibration(1,1)
    with pytest.raises(ValueError): adapter.command_opening(float('nan'))

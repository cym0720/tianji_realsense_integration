import ctypes
import threading
from types import SimpleNamespace

import pytest
from robot_integration.gripper.dh import DHGripper, DHGripperConfig, left_ag160, right_ag160
from robot_integration.gripper.dh.modbus import frame, ModbusError
from robot_integration.gripper.dh.tianji_transport import tianji_modbus_transport


class Function:
    def __init__(self, callback): self.callback = callback
    def __call__(self, *args): return self.callback(*args)


class Robot:
    def __init__(self):
        self.queue = []
        self.sent = []
        self.OnSetChDataB = Function(self.send)
        self.OnGetChDataB = Function(self.receive)
    def send(self, buffer, length, channel):
        request = bytes(buffer[:length]); self.sent.append(request)
        assert channel == 2 and request[0:2] == b'\x01\x03'
        self.queue.append((2, frame(b'\x01\x03\x02\x00\x01')))
        return True
    def receive(self, buffer, channel):
        pointer = ctypes.cast(channel, ctypes.POINTER(ctypes.c_long))
        assert pointer[0] == 2
        if not self.queue: return 0
        source, data = self.queue.pop(0)
        pointer[0] = source
        buffer[:len(data)] = data
        return len(data)


def setup_driver():
    sdk = Robot()
    driver = SimpleNamespace(config=SimpleNamespace(arms=('B',)), _sdk_lock=threading.RLock(),
                             _sdk=SimpleNamespace(robot=sdk), _require_connected=lambda: None,
                             _tool_queue_owners={}, _connection_generation=1)
    cfg = DHGripperConfig('AG-160-95', 'tianji:B:COM1', 1, 115200, timeout_s=0.1)
    return sdk, tianji_modbus_transport(cfg, driver, 'B', 2)


def test_read_register_through_sdk_and_crc_validation():
    sdk, bus = setup_driver()
    bus.open()
    assert bus.read_register(0x200) == 1
    assert sdk.sent == [frame(bytes.fromhex('010302000001'))]
    bus.close()


def test_unexpected_channel_is_not_silently_accepted():
    sdk, bus = setup_driver()
    sdk.queue.append((3, b'bad'))
    with pytest.raises(ModbusError, match='unexpected Tianji channel'):
        bus.open()
    assert not sdk.sent


def test_same_arm_rejects_two_queue_consumers_and_can_reopen():
    sdk = Robot()
    driver = SimpleNamespace(config=SimpleNamespace(arms=('B',)), _sdk_lock=threading.RLock(),
                             _sdk=SimpleNamespace(robot=sdk), _require_connected=lambda: None,
                             _tool_queue_owners={}, _connection_generation=1)
    cfg = DHGripperConfig('AG-160-95', 'tianji:B:COM1', 1, 115200, timeout_s=0.1)
    first = tianji_modbus_transport(cfg, driver, 'B', 2)
    second = tianji_modbus_transport(cfg, driver, 'B', 2)
    first.open()
    with pytest.raises(RuntimeError, match='already in use'):
        second.open()
    first.close()
    second.open()
    assert second.read_register(0x200) == 1
    second.close()


def test_transport_cannot_follow_robot_reconnect():
    sdk = Robot()
    driver = SimpleNamespace(config=SimpleNamespace(arms=('B',)), _sdk_lock=threading.RLock(),
                             _sdk=SimpleNamespace(robot=sdk), _require_connected=lambda: None,
                             _tool_queue_owners={}, _connection_generation=1)
    cfg = DHGripperConfig('AG-160-95', 'tianji:B:COM1', 1, 115200, timeout_s=0.1)
    bus = tianji_modbus_transport(cfg, driver, 'B', 2)
    bus.open()
    driver._connection_generation += 1
    with pytest.raises(RuntimeError, match='replaced connection'):
        bus.read_register(0x200)
    assert not sdk.sent
    bus.close()


def test_installed_right_gripper_uses_shared_robot_and_defaults_to_read_only():
    sdk = Robot()
    driver = SimpleNamespace(config=SimpleNamespace(arms=('B',)), _sdk_lock=threading.RLock(),
                             _sdk=SimpleNamespace(robot=sdk), _require_connected=lambda: None,
                             _tool_queue_owners={}, _connection_generation=1)
    with right_ag160(driver) as gripper:
        assert gripper.read_state().initialization_state == 1
        with pytest.raises(PermissionError):
            gripper.set_position(500)
    assert len(sdk.sent) == 3 and all(req[1] == 3 for req in sdk.sent)


def test_two_arm_queues_can_be_open_on_the_same_robot():
    left_sdk, right_sdk = Robot(), Robot()
    sdk = SimpleNamespace(OnSetChDataA=left_sdk.OnSetChDataB, OnGetChDataA=left_sdk.OnGetChDataB,
                          OnSetChDataB=right_sdk.OnSetChDataB, OnGetChDataB=right_sdk.OnGetChDataB)
    driver = SimpleNamespace(config=SimpleNamespace(arms=('A', 'B')), _sdk_lock=threading.RLock(),
                             _sdk=SimpleNamespace(robot=sdk), _require_connected=lambda: None,
                             _tool_queue_owners={}, _connection_generation=1)
    with left_ag160(driver) as left, right_ag160(driver) as right:
        assert left.read_state().initialization_state == right.read_state().initialization_state == 1
        assert set(driver._tool_queue_owners) == {'A', 'B'}
    assert not driver._tool_queue_owners
    assert len(left_sdk.sent) == len(right_sdk.sent) == 3

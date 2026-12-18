"""Exercise real pyserial I/O against a pseudo-terminal, without hardware."""
import os
import pty
import select
import threading
import time

import pytest

pytest.importorskip('serial')
from robot_integration.gripper.dh import DHGripper, DHGripperConfig
from robot_integration.gripper.dh.modbus import crc16, frame
from robot_integration.gripper.dh.modbus import ModbusRTU


def test_real_serial_pty_reads_and_position_write():
    master, slave = pty.openpty()
    path = os.ttyname(slave)
    cfg = DHGripperConfig(model='AG95_MB', port=path, slave_id=7, baudrate=115200,
                          timeout_s=0.5, read_only=False)
    registers = {0x0200: 1, 0x0201: 1, 0x0202: 420}
    requests = []
    errors = []
    stopping = threading.Event()

    def device():
        pending = bytearray()
        try:
            while not stopping.is_set():
                ready, _, _ = select.select([master], [], [], 0.05)
                if not ready:
                    continue
                pending.extend(os.read(master, 256))
                while len(pending) >= 8:
                    request = bytes(pending[:8])
                    del pending[:8]
                    assert crc16(request[:-2]) == int.from_bytes(request[-2:], 'little')
                    assert request[0] == 7
                    requests.append(request)
                    address = int.from_bytes(request[2:4], 'big')
                    if request[1] == 3:
                        assert request[4:6] == b'\x00\x01'
                        response = frame(bytes([7, 3, 2]) + registers[address].to_bytes(2, 'big'))
                    else:
                        assert request[1] == 6 and address == 0x0103
                        registers[0x0202] = int.from_bytes(request[4:6], 'big')
                        response = request
                    # Fragmentation exercises real serial reads, not a direct mock return.
                    os.write(master, response[:2])
                    time.sleep(0.002)
                    os.write(master, response[2:])
        except BaseException as exc:
            if not stopping.is_set():
                errors.append(exc)

    driver = DHGripper(cfg)
    thread = threading.Thread(target=device, daemon=True)
    try:
        driver.connect()
        thread.start()
        assert driver.read_state().position_raw == 420
        driver.set_position(600)
        assert driver.read_state().position_raw == 600
        assert len(requests) == 7
    finally:
        stopping.set()
        driver.close()
        thread.join(timeout=1)
        os.close(master)
        os.close(slave)
    assert not thread.is_alive()
    assert not errors


def test_fragmented_response_obeys_single_deadline():
    master, slave = pty.openpty()
    cfg = DHGripperConfig(model='AG95_MB', port=os.ttyname(slave), slave_id=7,
                          baudrate=115200, timeout_s=0.3)
    transport = ModbusRTU(cfg)
    stopping = threading.Event()

    def device():
        if select.select([master], [], [], 1)[0]:
            os.read(master, 8)
            if not stopping.wait(0.20):
                os.write(master, b'\x07\x03')

    thread = threading.Thread(target=device, daemon=True)
    try:
        transport.open()
        thread.start()
        start = time.monotonic()
        with pytest.raises(TimeoutError):
            transport.read_register(0x0200)
        elapsed = time.monotonic() - start
        assert 0.25 <= elapsed < 0.44
        with pytest.raises(RuntimeError, match='reconnect'):
            transport.read_register(0x0200)
    finally:
        stopping.set()
        thread.join(timeout=1)
        transport.close()
        os.close(master)
        os.close(slave)

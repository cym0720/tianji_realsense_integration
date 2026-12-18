"""Modbus RTU register transport; one request at a time, no write retries."""
import threading
import time


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def frame(payload: bytes) -> bytes:
    return payload + crc16(payload).to_bytes(2, "little")


class ModbusError(RuntimeError):
    pass


class ModbusRTU:
    def __init__(self, config, serial_factory=None):
        self.config = config
        self._factory = serial_factory
        self._serial = None
        self._lock = threading.Lock()
        self._last_finish = None
        self._healthy = False

    def open(self):
        with self._lock:
            if self._serial is not None:
                raise RuntimeError("gripper transport already open")
            if self._factory is None:
                try:
                    import serial
                except ImportError as exc:
                    raise ImportError("Install pyserial to use the DH gripper") from exc
                factory = serial.Serial
            else:
                factory = self._factory
            port = factory(port=self.config.port, baudrate=self.config.baudrate,
                           timeout=self.config.timeout_s, write_timeout=self.config.timeout_s,
                           bytesize=8, parity="N", stopbits=1, exclusive=True)
            try:
                # This assumes exclusive ownership of the serial bus. It removes
                # buffered replies from earlier sessions, not replies arriving later.
                port.reset_input_buffer()
            except BaseException:
                port.close()
                raise
            self._serial = port
            self._healthy = True
            self._last_finish = time.monotonic()

    def close(self):
        with self._lock:
            serial, self._serial = self._serial, None
            self._healthy = False
            if serial is not None:
                serial.close()

    def _read_exact(self, count, deadline):
        out = bytearray()
        while len(out) < count:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Modbus response timed out")
            # Each serial read must share the transaction deadline; otherwise
            # fragmented responses can consume a full timeout for every part.
            self._serial.timeout = remaining
            part = self._serial.read(count - len(out))
            if not part:
                raise TimeoutError("Modbus response timed out")
            out.extend(part)
        return bytes(out)

    def _exchange(self, request, expected_function):
        with self._lock:
            if self._serial is None or not self._healthy:
                raise RuntimeError("transport is not open or requires reconnect")
            if self._last_finish is not None:
                # 3.5 character silent interval, conservative 11 bits per character.
                gap = 3.5 * 11 / self.config.baudrate
                delay = gap - (time.monotonic() - self._last_finish)
                if delay > 0:
                    time.sleep(delay)
            try:
                if self._serial.write(request) != len(request):
                    raise ModbusError("partial request write; controller outcome unknown")
                self._serial.flush()
                deadline = time.monotonic() + self.config.timeout_s
                head = self._read_exact(2, deadline)
                if head[0] != self.config.slave_id:
                    raise ModbusError("unexpected slave ID")
                if head[1] == (expected_function | 0x80):
                    response = head + self._read_exact(3, deadline)
                    if crc16(response[:-2]) != int.from_bytes(response[-2:], "little"):
                        raise ModbusError("invalid CRC in exception response")
                    raise ModbusError(f"Modbus exception {response[2]}")
                if head[1] != expected_function:
                    raise ModbusError("unexpected Modbus function")
                if expected_function == 3:
                    length = self._read_exact(1, deadline)
                    if length != b"\x02":
                        raise ModbusError("unexpected register response length")
                    response = head + length + self._read_exact(4, deadline)
                else:
                    response = head + self._read_exact(6, deadline)
                if crc16(response[:-2]) != int.from_bytes(response[-2:], "little"):
                    raise ModbusError("invalid Modbus CRC")
                if expected_function == 6 and response != request:
                    raise ModbusError("write acknowledgement mismatch; controller outcome unknown")
                return response
            except Exception:
                # A late response could be mistaken for the next transaction.
                self._healthy = False
                raise
            finally:
                self._last_finish = time.monotonic()

    def read_register(self, address):
        if type(address) is not int or not 0 <= address <= 65535:
            raise ValueError("invalid register address")
        request = frame(bytes((self.config.slave_id, 3)) + address.to_bytes(2, "big") + b"\x00\x01")
        return int.from_bytes(self._exchange(request, 3)[3:5], "big")

    def write_register(self, address, value):
        if self.config.read_only:
            raise PermissionError("DH gripper transport is configured read-only")
        if type(address) is not int or type(value) is not int or not 0 <= address <= 65535 or not 0 <= value <= 65535:
            raise ValueError("invalid register address or value")
        request = frame(bytes((self.config.slave_id, 6)) + address.to_bytes(2, "big") + value.to_bytes(2, "big"))
        self._exchange(request, 6)

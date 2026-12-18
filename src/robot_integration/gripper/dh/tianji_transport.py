"""Experimental Modbus transport through a connected Tianji SDK instance.

The caller must own the entire arm's SDK receive queue. Other end tools sharing
the queue require a dispatcher and cannot be used concurrently with this class.
"""
import ctypes
import time
from .modbus import ModbusRTU, ModbusError


class _TianjiSerial:
    def __init__(self, driver, arm, channel, timeout):
        self.driver = driver
        self.arm = arm
        self.channel = channel
        self.timeout = timeout
        self._pending = bytearray()
        self._closed = False
        with driver._sdk_lock:
            driver._require_connected()
            if arm in driver._tool_queue_owners:
                raise RuntimeError(f'Tianji arm {arm} tool receive queue is already in use')
            self._generation = driver._connection_generation
            driver._tool_queue_owners[arm] = self

    def _check_session(self):
        self.driver._require_connected()
        if self._closed or self.driver._connection_generation != self._generation:
            raise RuntimeError('Tianji tool transport belongs to a closed or replaced connection')

    def _receive(self):
        data = (ctypes.c_ubyte * 256)()
        # SDK 100343 validates this input before returning the actual channel.
        channel = ctypes.c_long(self.channel)
        with self.driver._sdk_lock:
            self._check_session()
            fn = getattr(self.driver._sdk.robot, 'OnGetChData' + self.arm)
            fn.argtypes = [ctypes.POINTER(ctypes.c_ubyte), ctypes.POINTER(ctypes.c_long)]
            fn.restype = ctypes.c_long
            length = fn(data, ctypes.byref(channel))
        if length < 0 or length > 256:
            raise ModbusError('invalid Tianji SDK receive length')
        if length and channel.value != self.channel:
            raise ModbusError('unexpected Tianji channel; shared queue requires a dispatcher')
        return bytes(data[:length])

    def reset_input_buffer(self):
        # Never silently discard data belonging to another end tool.
        if self._receive():
            raise ModbusError('receive queue is not empty; inspect the bus before using it')

    def write(self, payload):
        if self._pending:
            raise ModbusError('unexpected pending response bytes')
        data = (ctypes.c_ubyte * 256)()
        data[:len(payload)] = payload
        with self.driver._sdk_lock:
            self._check_session()
            fn = getattr(self.driver._sdk.robot, 'OnSetChData' + self.arm)
            fn.argtypes = [ctypes.POINTER(ctypes.c_ubyte), ctypes.c_long, ctypes.c_long]
            fn.restype = ctypes.c_bool
            sent = fn(data, len(payload), self.channel)
        if not sent:
            raise ModbusError('Tianji send failed; device outcome unknown')
        return len(payload)

    def flush(self):
        pass  # SDK has queued UDP; it does not provide a serial-drain API.

    def read(self, size):
        deadline = time.monotonic() + self.timeout
        while len(self._pending) < size and time.monotonic() < deadline:
            self._pending.extend(self._receive())
            if len(self._pending) < size:
                time.sleep(min(0.002, max(0, deadline - time.monotonic())))
        result = bytes(self._pending[:size])
        del self._pending[:size]
        return result

    def close(self):
        with self.driver._sdk_lock:
            if self.driver._tool_queue_owners.get(self.arm) is self:
                del self.driver._tool_queue_owners[self.arm]
            self._closed = True  # The robot driver owns the SDK connection.


def tianji_modbus_transport(config, driver, arm, channel):
    """Create a transport; caller must connect the robot before opening it."""
    if arm not in ('A', 'B') or arm not in driver.config.arms:
        raise ValueError('arm must be configured A or B')
    if channel not in (2, 3):
        raise ValueError('channel must be 2 (COM1) or 3 (COM2)')
    return ModbusRTU(config, lambda **kwargs: _TianjiSerial(driver, arm, channel, kwargs['timeout']))

"""DH Modbus gripper API, independent of higher-level robot frameworks."""
from dataclasses import dataclass
import math
import time
from .modbus import ModbusRTU

AG_MODELS = frozenset(("AG-160-95", "AG-105-145"))


@dataclass(frozen=True)
class GripperState:
    position_raw: int
    initialization_state: int
    grasp_state: int
    received_monotonic_ns: int


class DHGripper:
    """PGC/PGE/PGI/CGC/AG95 Modbus registers; other protocols are not implied.

    Construction and connect never initialize or move the gripper. The timestamp
    is taken after the last sequential register read, not a device timestamp.
    """
    def __init__(self, config, transport=None):
        self.config = config
        self._transport = transport if transport is not None else ModbusRTU(config)
        self._ag_initialization_pending = False

    def connect(self):
        self._transport.open()

    def close(self):
        self._transport.close()

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *args):
        self.close()

    def read_state(self):
        # Separate Modbus transactions; values are not an atomic device snapshot.
        init = self._transport.read_register(0x0200)
        grasp = self._transport.read_register(0x0201)
        pos = self._transport.read_register(0x0202)
        return GripperState(pos, init, grasp, time.monotonic_ns())

    def _require_write(self):
        if self.config.read_only:
            raise PermissionError("DH gripper is configured read-only")

    def initialize(self, mode=None):
        """Explicitly initialize. Both modes physically move the gripper.

        AG home uses the previously saved stroke; calibrate traverses both ends.
        Neither command saves parameters to flash.
        """
        self._require_write()
        if mode is None:
            mode = "home" if self.config.model in AG_MODELS else "calibrate"
        if mode not in ("home", "calibrate"):
            raise ValueError("initialization mode must be 'home' or 'calibrate'")
        if mode == "home" and self.config.model not in AG_MODELS:
            raise ValueError("home initialization is only verified for AG manual models")
        if self.config.model in AG_MODELS:
            # Set before sending: even a failed write may have reached the device.
            self._ag_initialization_pending = True
        self._transport.write_register(0x0100, 0x01 if mode == "home" else 0xA5)

    def wait_for_initialization(self, timeout_s=10.0, poll_interval_s=0.05):
        """Confirm AG reports initialization in progress, followed by success."""
        if self.config.model not in AG_MODELS or not self._ag_initialization_pending:
            raise RuntimeError("no pending AG initialization")
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0
               for v in (timeout_s, poll_interval_s)):
            raise ValueError("timeout and polling interval must be finite and positive")
        deadline = time.monotonic() + timeout_s
        saw_in_progress = False
        while time.monotonic() < deadline:
            state = self._transport.read_register(0x0200)
            if state == 2:
                saw_in_progress = True
            elif state == 1 and saw_in_progress:
                self._ag_initialization_pending = False
                return
            elif state not in (0, 1):
                raise RuntimeError(f"unknown AG initialization state {state}")
            time.sleep(min(poll_interval_s, max(0, deadline - time.monotonic())))
        raise TimeoutError("AG initialization transition not confirmed; inspect device")

    def _require_initialized(self):
        if self.config.model in AG_MODELS:
            if self._ag_initialization_pending:
                raise RuntimeError("AG initialization pending; wait for confirmed completion")
            state = self._transport.read_register(0x0200)
            if state != 1:
                raise RuntimeError(f"AG gripper is not initialized (state={state})")

    def set_position(self, position_raw):
        self._require_write()
        if type(position_raw) is not int or not 0 <= position_raw <= 1000:
            raise ValueError("position_raw must be an integer in 0..1000")
        self._require_initialized()
        self._transport.write_register(0x0103, position_raw)

    def set_force(self, value):
        self._write_bounded(0x0101, value, self.config.force_range, "force")

    def set_speed(self, value):
        if self.config.model in AG_MODELS:
            raise NotImplementedError("AG manual V2.5 does not specify a speed register")
        self._write_bounded(0x0104, value, self.config.speed_range, "speed")

    def _write_bounded(self, address, value, bounds, name):
        self._require_write()
        if bounds is None:
            raise ValueError(f"verified {name}_range is required")
        if type(value) is not int or not bounds[0] <= value <= bounds[1]:
            raise ValueError(f"{name} outside configured range")
        self._require_initialized()
        self._transport.write_register(address, value)

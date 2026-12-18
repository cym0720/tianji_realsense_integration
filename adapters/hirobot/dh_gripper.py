"""Read-only hiRobot opening adapter for DH Modbus grippers.

Import this module once before hiRobot builds the robot to register the driver.
It intentionally has no command path until stop semantics are verified.
"""
import logging
import threading
import time

from hirobot.core.stamps import StampCounter
from hirobot.devices.end_effector import EndEffectorDriver, OpeningState, register_end_effector
from robot_integration.gripper.dh import DHGripper, DHGripperConfig
from robot_integration.gripper.dh.opening import OpeningCalibration

logger = logging.getLogger(__name__)


@register_end_effector("dh_modbus_readonly")
class DHReadOnlyGripper(EndEffectorDriver):
    interfaces = ("opening",)

    def __init__(self, name, joints, model, port, slave_id, baudrate, closed_raw, open_raw,
                 timeout_s=0.3, poll_hz=10.0, stale_s=1.0, read_only=True, network_interface=None):
        if read_only is not True:
            raise ValueError("dh_modbus_readonly supports read-only operation only")
        super().__init__(name, joints, read_only=True)
        if isinstance(poll_hz, bool) or not isinstance(poll_hz, (int, float)) or not 0 < poll_hz <= 100:
            raise ValueError("poll_hz must be in (0, 100]")
        if isinstance(stale_s, bool) or not isinstance(stale_s, (int, float)) or not 0 < stale_s < float('inf'):
            raise ValueError("stale_s must be finite and positive")
        self._gripper = DHGripper(DHGripperConfig(model=model, port=port, slave_id=slave_id,
                                                   baudrate=baudrate, timeout_s=timeout_s, read_only=True))
        self._calibration = OpeningCalibration(closed_raw, open_raw)
        self._interval = 1 / poll_hz
        self._stale_s = stale_s
        self._stamps = StampCounter()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._state = None
        self._connected = False

    def _poll_once(self):
        raw = self._gripper.read_state()
        opening = self._calibration.from_raw(raw.position_raw)
        stamp = self._stamps.tick(raw.received_monotonic_ns / 1e9)
        state = OpeningState(opening, stamp, extra={"initialization_state": raw.initialization_state,
                                                    "grasp_state": raw.grasp_state,
                                                    "position_raw": raw.position_raw})
        with self._lock:
            self._state = state

    def _poll_loop(self):
        while not self._stop.wait(self._interval):
            try:
                self._poll_once()
            except Exception:
                # Transport becomes invalid after an error; do not spin/retry.
                logger.exception("%s gripper polling stopped; disconnect and reconnect", self.name)
                return

    def connect(self):
        if self._connected:
            raise RuntimeError(f"{self.name}: already connected")
        self._gripper.connect()
        try:
            self._poll_once()
            self._stop.clear()
            self._thread = threading.Thread(target=self._poll_loop, name=f"{self.name}-poll", daemon=True)
            self._thread.start()
            self._connected = True
        except BaseException:
            self._gripper.close()
            raise

    def get_state(self):
        with self._lock:
            state = self._state
        if not self._connected or state is None:
            raise RuntimeError(f"{self.name}: not connected or no state")
        age = time.monotonic() - state.stamp.t
        if age < 0 or age > self._stale_s:
            raise TimeoutError(f"{self.name}: state is stale ({age:.3f}s)")
        return state

    def command_opening(self, opening):
        raise PermissionError("DH hiRobot command path is disabled; stop behavior is unverified")

    def damp(self):
        # Read-only adapter sends no commands and has no motor-control channel.
        return None

    def disconnect(self):
        self._stop.set()
        thread = self._thread
        if thread is not None:
            # Three serial reads each have a bounded timeout; never close while active.
            thread.join(timeout=3 * self._gripper.config.timeout_s + 1)
            if thread.is_alive():
                raise RuntimeError(f"{self.name}: poll thread did not stop; transport not closed")
            self._thread = None
        self._connected = False
        with self._lock:
            self._state = None
        self._gripper.close()

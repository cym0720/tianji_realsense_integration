"""Tianji Marvin dual-arm adapter. No SDK import or connection at module import."""
import math
import ctypes
from collections import deque
import threading
import time
from typing import Callable

from .config import TianjiConfig
from .models import ArmState


def _vendor_sdk():
    try:
        from SDK_PYTHON.fx_robot import DCSS, Marvin_Robot
    except ImportError as exc:
        raise ImportError("Tianji SDK is unavailable; configure the project .venv per docs/devices/tianji_sdk.md") from exc
    return Marvin_Robot(), DCSS()


class TianjiDriver:
    """SDK adapter with one state polling thread and serialized SDK calls.

    Public joint units are radians/radians per second. Connect does not change
    modes or command motion. Motion is rejected unless explicitly configured.
    """

    def __init__(self, config: TianjiConfig, sdk_factory: Callable = _vendor_sdk):
        self.config = config
        self._sdk_factory = sdk_factory
        self._sdk = None
        self._dcss = None
        self._connected = False
        self._sdk_lock = threading.RLock()
        self._connection_generation = 0
        self._tool_queue_owners = {}
        self._state_lock = threading.Lock()
        self._operation_lock = threading.Lock()
        self._states = {}
        self._history = {arm: deque(maxlen=config.state_buffer_size) for arm in config.arms}
        self._stop = threading.Event()
        self._thread = None
        self._last_poll_error = None
        self._release_uncertain = False

    def connect(self):
        if self._connected or self._sdk is not None:
            raise RuntimeError("driver already connected")
        self._sdk, self._dcss = self._sdk_factory()
        try:
            with self._sdk_lock:
                if not self._sdk.connect(self.config.ip):
                    raise ConnectionError("Tianji SDK connection failed")
                self._connected = True
                self._connection_generation += 1
            # Require two distinct frame serials from each configured arm; a
            # successful SDK link alone does not prove feedback is flowing.
            deadline = time.monotonic() + self.config.connect_timeout_s
            first = {}
            refreshed = set()
            while time.monotonic() < deadline:
                self._poll_once()
                with self._state_lock:
                    for arm, state in self._states.items():
                        if arm not in first:
                            first[arm] = state.frame_serial
                        elif first[arm] != state.frame_serial:
                            refreshed.add(arm)
                if all(arm in refreshed for arm in self.config.arms):
                    break
                time.sleep(min(1 / self.config.poll_hz, 0.05))
            else:
                raise TimeoutError("Tianji feedback did not advance for all configured arms")
            self._stop.clear()
            self._thread = threading.Thread(target=self._poll_loop, name="tianji-state", daemon=True)
            self._thread.start()
        except BaseException:
            self.close()
            raise

    def _poll_once(self):
        with self._sdk_lock:
            self._require_connected()
            data = self._sdk.subscribe(self._dcss)
        now = time.monotonic_ns()
        parsed = {}
        for arm in self.config.arms:
            index = 0 if arm == "A" else 1
            try:
                output = data["outputs"][index]
                state = data["states"][index]
                positions = tuple(math.radians(float(v)) for v in output["fb_joint_pos"])
                velocities = tuple(math.radians(float(v)) for v in output["fb_joint_vel"])
                if len(positions) != 7 or len(velocities) != 7 or not all(math.isfinite(v) for v in positions + velocities):
                    raise ValueError("joint feedback must contain seven finite values")
                parsed[arm] = (positions, velocities, int(output["frame_serial"]), int(state["cur_state"]), int(state["err_code"]))
            except (KeyError, IndexError, TypeError, ValueError) as exc:
                raise ValueError(f"invalid {arm} arm feedback") from exc
        with self._state_lock:
            for arm, (pos, vel, serial, mode, error) in parsed.items():
                previous = self._states.get(arm)
                if previous is None or serial != previous.frame_serial:
                    self._states[arm] = ArmState(arm, pos, vel, serial, mode, error, now)
                    self._history[arm].append(self._states[arm])
            self._last_poll_error = None

    def _poll_loop(self):
        while not self._stop.is_set():
            start = time.monotonic()
            try:
                self._poll_once()
            except Exception as exc:
                with self._state_lock:
                    self._last_poll_error = str(exc)
            self._stop.wait(max(0, 1 / self.config.poll_hz - (time.monotonic() - start)))

    def _require_connected(self):
        if not self._connected:
            raise RuntimeError("Tianji driver is not connected")

    def get_state(self, arm: str) -> ArmState:
        self._require_connected()
        if arm not in self.config.arms:
            raise ValueError(f"arm {arm!r} is not configured")
        with self._state_lock:
            state = self._states.get(arm)
        if state is None or time.monotonic_ns() - state.received_monotonic_ns > self.config.max_state_age_s * 1e9:
            raise TimeoutError(f"arm {arm} has no fresh feedback")
        return state

    def get_state_nearest(self, arm: str, target_monotonic_ns: int, max_delta_s: float) -> ArmState | None:
        """Nearest buffered reading by host receipt time; not device capture time."""
        self._require_connected()
        if arm not in self.config.arms:
            raise ValueError(f"arm {arm!r} is not configured")
        if type(target_monotonic_ns) is not int or target_monotonic_ns < 0 or not math.isfinite(max_delta_s) or max_delta_s < 0:
            raise ValueError("invalid timestamp or maximum delta")
        with self._state_lock:
            history = tuple(self._history[arm])
        if not history:
            return None
        state = min(history, key=lambda s: abs(s.received_monotonic_ns - target_monotonic_ns))
        return state if abs(state.received_monotonic_ns - target_monotonic_ns) <= max_delta_s * 1e9 else None

    def get_health(self):
        with self._state_lock:
            return {"connected": self._connected, "last_poll_error": self._last_poll_error,
                    "latest_timestamps_ns": {arm: state.received_monotonic_ns for arm, state in self._states.items()}}

    def get_servo_errors(self, arm: str) -> tuple[int, ...]:
        """Read all seven servo error parameters, rejecting failed queries.

        The vendor function writes a C long; use c_long rather than the vendor
        Python wrapper's c_int on 64-bit hosts. The query itself sends SDK data.
        """
        if arm not in self.config.arms:
            raise ValueError(f"arm {arm!r} is not configured")
        with self._operation_lock, self._sdk_lock:
            self._require_connected()
            func = self._sdk.robot.OnGetIntPara
            func.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_long)]
            func.restype = ctypes.c_long
            result = []
            for axis in range(7):
                name = f"SERVO{0 if arm == 'A' else 1}ERR{axis}".encode("ascii")
                param = ctypes.create_string_buffer(name, 30)
                value = ctypes.c_long(-1)
                status = func(param, ctypes.byref(value))
                if status != 0:
                    raise RuntimeError(f"servo query {name.decode()} failed with status {status}")
                result.append(value.value)
            return tuple(result)

    def _require_motion(self, arm: str):
        if self.config.read_only:
            raise PermissionError("Tianji driver is configured read-only")
        if arm not in self.config.arms:
            raise ValueError(f"arm {arm!r} is not configured")
        if arm not in self.config.joint_limits_rad or self.config.speed_percent is None or self.config.acceleration_percent is None:
            raise ValueError("verified joint limits and speed/acceleration percentages are required")
        state = self.get_state(arm)
        if state.error_code != 0 or state.mode == 100:
            raise RuntimeError(f"arm {arm} reports fault {state.error_code}, mode {state.mode}")
        return state

    def _batch(self, operations):
        with self._sdk_lock:
            self._require_connected()
            # SDK OnSetSend is queued asynchronously; OnClearSet returns false
            # while that queue is busy. Retry only the unsent batch setup, never
            # an operation or a send whose controller outcome may be unknown.
            deadline = time.monotonic() + 0.2
            while not self._sdk.clear_set():
                if time.monotonic() >= deadline:
                    raise RuntimeError("SDK clear_set failed: send queue remained busy")
                time.sleep(0.002)
            for description, operation in operations:
                try:
                    result = operation()
                except Exception:
                    self._sdk.clear_set()
                    raise
                if not result:
                    self._sdk.clear_set()
                    raise RuntimeError(f"SDK {description} failed")
            if not self._sdk.send_cmd():
                raise RuntimeError("SDK send_cmd failed; controller outcome is unknown")

    def clear_faults(self, arm: str, timeout_s: float = 5.0):
        """Explicitly clear faults and verify a later feedback sample.

        The vendor's OnClearErr is a void function. Its Python wrapper catches
        exceptions and has no reliable return status, so feedback is decisive.
        """
        if self.config.read_only:
            raise PermissionError("Tianji driver is configured read-only")
        if arm not in self.config.arms:
            raise ValueError(f"arm {arm!r} is not configured")
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("timeout must be finite and positive")
        with self._operation_lock:
            self.get_state(arm)
            def clear():
                self._sdk.clear_error(arm)
                return True
            self._batch([("clear_error", clear)])
            initial_serial = self.get_state(arm).frame_serial
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                state = self.get_state(arm)
                if state.frame_serial != initial_serial and state.error_code == 0 and state.mode != 100:
                    return state
                time.sleep(min(1 / self.config.poll_hz, 0.05))
            raise TimeoutError(f"arm {arm} fault did not clear in feedback")

    def soft_stop(self, arm: str | None = None):
        """Send the controller's soft emergency stop; allowed in read-only mode.

        Not batched: an emergency command must not queue behind other SDK
        operations. The vendor wrapper swallows exceptions and returns None,
        so only an explicit False is treated as a rejection.
        """
        if arm is None:
            key = "AB" if set(self.config.arms) == {"A", "B"} else self.config.arms[0]
        else:
            if arm not in self.config.arms:
                raise ValueError(f"arm {arm!r} is not configured")
            key = arm
        with self._operation_lock, self._sdk_lock:
            self._require_connected()
            result = self._sdk.soft_stop(key)
        if result is False:
            raise RuntimeError(f"controller rejected soft stop for {key}")
        return result

    def prepare_position_mode(self, arm: str, timeout_s: float = 5.0):
        """Set configured speed and position mode; wait for fresh mode feedback."""
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("timeout must be finite and positive")
        with self._operation_lock:
            self._require_motion(arm)
            self._batch([("set_vel_acc", lambda: self._sdk.set_vel_acc(arm, self.config.speed_percent, self.config.acceleration_percent))])
            self._batch([("set_state", lambda: self._sdk.set_state(arm, 1))])
            initial_serial = self.get_state(arm).frame_serial
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                state = self._require_motion(arm)
                if state.mode == 1 and state.frame_serial != initial_serial:
                    return
                time.sleep(min(1 / self.config.poll_hz, 0.05))
            raise TimeoutError(f"arm {arm} did not enter position mode")

    def move_joints(self, arm: str, target_rad, timeout_s: float | None = None):
        """Send one arm's target and wait for fresh position feedback."""
        return self.move_arms({arm: target_rad}, timeout_s=timeout_s)[arm]

    @staticmethod
    def _normalize_targets(targets_rad):
        if not targets_rad or not hasattr(targets_rad, "items"):
            raise ValueError("targets must be a nonempty arm-to-target mapping")
        targets = {}
        for arm, values in targets_rad.items():
            target = tuple(float(v) for v in values)
            if len(target) != 7 or not all(math.isfinite(v) for v in target):
                raise ValueError("target must contain seven finite joint values in radians")
            targets[arm] = target
        return targets

    def _send_joint_targets_locked(self, targets):
        for arm, target in targets.items():
            state = self._require_motion(arm)
            if state.mode != 1:
                raise RuntimeError(f"arm {arm} is not in position mode")
            if any(not lo <= x <= hi for x, (lo, hi) in zip(target, self.config.joint_limits_rad[arm])):
                raise ValueError(f"arm {arm} target exceeds configured joint limits")
        operations = [("set_joint_cmd_pose", lambda arm=arm, target=target:
                       self._sdk.set_joint_cmd_pose(arm, [math.degrees(v) for v in target]))
                      for arm, target in targets.items()]
        self._batch(operations)

    def move_arms(self, targets_rad, timeout_s: float | None = None):
        """Queue one or both arms in one SDK batch and verify each reaches its target.

        A single batch is not evidence of synchronized physical motion. On a
        timeout the controller may still be moving; no automatic stop is sent.
        """
        targets = self._normalize_targets(targets_rad)
        timeout = self.config.motion_timeout_s if timeout_s is None else timeout_s
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be finite and positive")
        with self._operation_lock:
            self._send_joint_targets_locked(targets)
            initial_serial = {arm: self.get_state(arm).frame_serial for arm in targets}
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                reached = {}
                for arm, target in targets.items():
                    state = self._require_motion(arm)
                    if state.mode != 1:
                        raise RuntimeError(f"arm {arm} left position mode")
                    if state.frame_serial != initial_serial[arm] and all(abs(x - y) <= self.config.tolerance_rad for x, y in zip(state.positions_rad, target)):
                        reached[arm] = state
                if len(reached) == len(targets):
                    return reached
                time.sleep(min(1 / self.config.poll_hz, 0.05))
            raise TimeoutError(f"arms {list(targets)} target not reached within {timeout}s")

    def send_joint_targets(self, targets_rad):
        """Send one nonblocking position-target batch for one or both arms.

        Returning means only that the SDK accepted the batch send; it does not
        confirm motion or arrival. If an SDK operation or send fails, the
        controller outcome may be unknown and callers must not blindly retry.
        """
        targets = self._normalize_targets(targets_rad)
        with self._operation_lock:
            self._send_joint_targets_locked(targets)

    def close(self):
        with self._operation_lock:
            self._close()

    def _close(self):
        if self._release_uncertain:
            raise RuntimeError("SDK release previously failed; ownership remains uncertain")
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            if self._thread.is_alive():
                raise RuntimeError("Tianji polling thread did not stop; SDK not released")
            self._thread = None
        with self._sdk_lock:
            sdk = self._sdk
            self._connected = False
            if sdk is not None:
                try:
                    released = sdk.release_robot()
                except Exception:
                    self._release_uncertain = True
                    raise
                if not released:
                    self._release_uncertain = True
                    raise RuntimeError("SDK release failed; ownership remains uncertain")
            self._sdk = None
            self._dcss = None
        with self._state_lock:
            self._states.clear()
            for history in self._history.values():
                history.clear()

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

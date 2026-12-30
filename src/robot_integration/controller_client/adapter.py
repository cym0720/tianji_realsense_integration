"""Read-only Rig adapters for the controller telemetry diagnostic."""
from collections import deque
import math
import threading
import time
from types import SimpleNamespace

from robot_integration.information.robot import ArmState, GripperState
from robot_integration.controller_client import ControllerClient

class RemoteRobot:
    """Collect unique remote device readings using host receive timestamps.

    The timestamp marks receipt of the first snapshot carrying the reading,
    not the physical sample time. No controller clock mapping is implied.
    """
    def __init__(self, host, port, *, max_age_s=1.0, history_size=128, arms=("A", "B")):
        if (isinstance(max_age_s, bool) or not isinstance(max_age_s, (int, float)) or
                not math.isfinite(max_age_s) or max_age_s <= 0 or
                type(history_size) is not int or history_size < 1):
            raise ValueError('positive max_age_s and history_size required')
        self.client = ControllerClient(host, port)
        arms = tuple(arms)
        if arms not in (('A',), ('B',), ('A', 'B'), ('B', 'A')):
            raise ValueError('expected unique arm names A and/or B')
        self.config = SimpleNamespace(arms=arms)
        self._max_age_s = max_age_s
        self._history = {arm: deque(maxlen=history_size) for arm in self.config.arms}
        self._grippers = {}
        self._ids = {}
        self._generation = None
        self._last_error = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    def connect(self):
        if self._thread is not None:
            raise RuntimeError('remote robot already started')
        self._stop.clear()
        self.client.start()
        self._thread = threading.Thread(target=self._collect, name='controller-cache', daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
            if self._thread.is_alive():
                raise RuntimeError('controller cache thread did not stop')
            self._thread = None
        self.client.close()
        with self._lock:
            self._clear()

    def _clear(self):
        for history in self._history.values():
            history.clear()
        self._grippers.clear()
        self._ids.clear()
        self._generation = None

    def _collect(self):
        while not self._stop.wait(.01):
            try:
                snap = self.client.get_snapshot(max_age_s=self._max_age_s)
            except (ValueError, TypeError) as exc:
                with self._lock:
                    self._clear()
                    self._last_error = str(exc)
                continue
            with self._lock:
                if snap is None:
                    self._clear()
                    continue
                if snap.connection_generation != self._generation:
                    self._clear()
                    self._generation = snap.connection_generation
                self._last_error = None
                for side, arm in (('left', 'A'), ('right', 'B')):
                    if arm not in self._history:
                        continue
                    value = snap.arms[side]
                    key = ('arm', side)
                    if value is None or not snap.device_is_fresh('arms', side, int(self._max_age_s * 1e9)):
                        self._history[arm].clear()
                        self._ids.pop(key, None)
                    elif self._ids.get(key) != (value.controller_receive_ns, value.frame_serial):
                        self._history[arm].append(ArmState(arm, value.positions_rad, value.velocities_rad_s,
                                                           value.frame_serial, value.mode, value.error_code,
                                                           snap.host_receive_ns))
                        self._ids[key] = (value.controller_receive_ns, value.frame_serial)
                # Both grippers remain observable even for a single-arm view.
                for side in ('left', 'right'):
                    grip = snap.grippers[side]
                    key = ('gripper', side)
                    if grip is None or not snap.device_is_fresh('grippers', side, int(self._max_age_s * 1e9)):
                        self._grippers.pop(side, None)
                        self._ids.pop(key, None)
                    elif self._ids.get(key) != grip.controller_receive_ns:
                        self._grippers[side] = GripperState(grip.position_raw, grip.initialization_state,
                                                            grip.grasp_state, snap.host_receive_ns)
                        self._ids[key] = grip.controller_receive_ns

    def _current(self):
        try:
            latest = self.client.get_snapshot(max_age_s=self._max_age_s)
        except (ValueError, TypeError) as exc:
            raise TimeoutError('controller telemetry is invalid') from exc
        if latest is None or latest.connection_generation != self._generation:
            raise TimeoutError('controller telemetry is unavailable or stale')
        return latest

    def get_state(self, arm):
        with self._lock:
            latest = self._current()
            if arm not in self._history:
                raise ValueError(f'unknown arm {arm!r}')
            side = 'left' if arm == 'A' else 'right'
            if not latest.device_is_fresh('arms', side, int(self._max_age_s * 1e9)):
                raise TimeoutError(f'arm {arm} is unavailable or stale at controller')
            value = latest.arms[side]
            assert value is not None  # device_is_fresh above checked the same immutable snapshot
            history = self._history[arm]
            same = self._ids.get(('arm', side)) == (value.controller_receive_ns, value.frame_serial)
            first_receive = history[-1].received_monotonic_ns if history and same else latest.host_receive_ns
            if not 0 <= time.monotonic_ns() - first_receive <= self._max_age_s * 1e9:
                raise TimeoutError(f'arm {arm} has no fresh telemetry')
            return ArmState(arm, value.positions_rad, value.velocities_rad_s, value.frame_serial,
                            value.mode, value.error_code, first_receive)

    def get_state_nearest(self, arm, target_monotonic_ns, max_delta_s):
        with self._lock:
            latest = self._current()
            if arm not in self._history:
                raise ValueError(f'unknown arm {arm!r}')
            side = 'left' if arm == 'A' else 'right'
            if not latest.device_is_fresh('arms', side, int(self._max_age_s * 1e9)):
                return None
            if not self._history[arm]:
                return None
            value = min(self._history[arm], key=lambda item: abs(item.received_monotonic_ns - target_monotonic_ns))
            return value if abs(value.received_monotonic_ns - target_monotonic_ns) <= max_delta_s * 1e9 else None

    def get_gripper(self, side):
        with self._lock:
            latest = self._current()
            if not latest.device_is_fresh('grippers', side, int(self._max_age_s * 1e9)):
                raise TimeoutError(f'gripper {side} is unavailable or stale at controller')
            value = latest.grippers[side]
            assert value is not None
            cached = self._grippers.get(side)
            same = self._ids.get(('gripper', side)) == value.controller_receive_ns
            first_receive = cached.received_monotonic_ns if cached is not None and same else latest.host_receive_ns
            if not 0 <= time.monotonic_ns() - first_receive <= self._max_age_s * 1e9:
                raise TimeoutError(f'gripper {side} has no fresh telemetry')
            return GripperState(value.position_raw, value.initialization_state, value.grasp_state, first_receive)

    def get_health(self):
        with self._lock:
            try:
                self._current()
                connected = True
            except TimeoutError:
                connected = False
            return {'connected': connected, 'generation': self._generation, 'last_error': self._last_error}

    def soft_stop(self):
        raise PermissionError('remote telemetry is read-only; no stop command is available')


class RemoteGripper:
    def __init__(self, robot, side):
        self.robot, self.side = robot, side

    def connect(self):
        pass

    def close(self):
        pass

    def read_state(self):
        return self.robot.get_gripper(self.side)

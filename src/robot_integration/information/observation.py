"""Framework-neutral, approximate host-time observations for integration."""
from dataclasses import dataclass
import logging
from types import MappingProxyType
from typing import Mapping
import math
import time

from robot_integration.information.robot import ArmState, GripperState, same_telemetry_session
from robot_integration.information.camera import FrameSet, RGBDFrameSet

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class Observation:
    cameras: FrameSet | RGBDFrameSet
    arms: Mapping[str, ArmState]
    grippers: Mapping[str, GripperState]
    reference_time_ns: int
    skew_ns: Mapping[str, int]
    time_basis: str = 'host_receive_monotonic'
    controller_frame: object | None = None


@dataclass(frozen=True)
class ControllerFrameEvent:
    serial: int
    controller_monotonic_ns: int
    mapped_host_monotonic_ns: int
    host_poll_monotonic_ns: int
    mapped_to_host_poll_ns: int


class ObservationSampler:
    """Join already running components; never opens, closes or commands them.

    Remote device timestamps mark the first observed status packet on the host,
    not register reads. Skew bounds do not imply simultaneous exposure,
    simultaneous register values or synchronized controller clocks.
    """
    def __init__(self, robot, grippers, cameras, *, max_skew_s=0.1,
                 frame_events=None, controller_clock=None, require_controller_event=False):
        if isinstance(max_skew_s, bool) or not isinstance(max_skew_s, (float, int)) or not math.isfinite(max_skew_s) or max_skew_s <= 0:
            raise ValueError('max_skew_s must be finite and positive')
        if set(grippers) != {'left', 'right'}:
            raise ValueError('both left and right grippers are required')
        self.robot = robot
        self.grippers = dict(grippers)
        self.cameras = cameras
        self.max_skew_s = max_skew_s
        if require_controller_event and (frame_events is None or controller_clock is None):
            raise ValueError('required controller events need a frame stream and live clock')
        self.frame_events = frame_events
        self.controller_clock = controller_clock
        self.require_controller_event = require_controller_event
        self._gripper_errors = {}

    def sample(self):
        get_health = getattr(self.robot, 'get_health', None)
        initial = get_health() if get_health is not None else {}
        grippers = {}
        gripper_errors = []
        for side, gripper in self.grippers.items():
            try:
                grippers[side] = gripper.read_state()
            except Exception as exc:
                error = f"{type(exc).__name__}: {exc}"
                if self._gripper_errors.get(side) != error:
                    logger.warning("gripper %s state unavailable: %s", side, error)
                    self._gripper_errors[side] = error
                gripper_errors.append(side)
            else:
                if self._gripper_errors.pop(side, None) is not None:
                    logger.info("gripper %s state recovered", side)
        # An Observation is a complete synchronized bundle. Keep partial data
        # out of that API, while allowing the caller's sampling loop to continue.
        if gripper_errors:
            return None
        cameras = self.cameras.latest_frameset()
        if cameras is None:
            return None
        if isinstance(cameras, RGBDFrameSet):
            target = cameras.reference_time_ns
        else:
            target = cameras.frames[cameras.reference].received_monotonic_ns
        try:
            arms = {side: self.robot.get_state_nearest(arm, target, self.max_skew_s)
                    for side, arm in (('left', 'A'), ('right', 'B'))}
        except TimeoutError:
            # The controller can disconnect after the gripper reads but before
            # arm matching. This yields no complete observation for this cycle.
            return None
        if any(state is None for state in arms.values()):
            return None
        if get_health is not None and 'generation' in initial and not same_telemetry_session(initial, get_health()):
            return None
        offsets = {**{f'arm.{name}': state.received_monotonic_ns - target for name, state in arms.items()},
                   **{f'gripper.{name}': state.received_monotonic_ns - target for name, state in grippers.items()}}
        if any(abs(skew) > self.max_skew_s * 1e9 for skew in offsets.values()):
            return None
        controller_frame = None
        if self.frame_events is not None and self.controller_clock is not None:
            left, right = arms['left'], arms['right']
            if left.frame_serial == right.frame_serial:
                source_ns = self.frame_events.get(left.frame_serial)
                if source_ns is not None:
                    mapped_ns = self.controller_clock.map_event(source_ns, time.monotonic_ns())
                    if mapped_ns is not None:
                        delay_ns = left.received_monotonic_ns - mapped_ns
                        if -20_000_000 <= delay_ns <= 100_000_000:
                            controller_frame = ControllerFrameEvent(left.frame_serial, source_ns, mapped_ns,
                                                                    left.received_monotonic_ns, delay_ns)
        if self.require_controller_event and controller_frame is None:
            return None
        return Observation(cameras, MappingProxyType(arms), MappingProxyType(grippers), target,
                           MappingProxyType(offsets), controller_frame=controller_frame)

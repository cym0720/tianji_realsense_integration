"""Framework-neutral, approximate host-time observations for integration."""
from dataclasses import dataclass
from types import MappingProxyType
from typing import Mapping
import math

from robot_integration.body.tianji.models import ArmState
from robot_integration.gripper.dh.driver import GripperState
from robot_integration.messaging.camera import FrameSet, RGBDFrameSet


@dataclass(frozen=True)
class Observation:
    cameras: FrameSet | RGBDFrameSet
    arms: Mapping[str, ArmState]
    grippers: Mapping[str, GripperState]
    reference_time_ns: int
    skew_ns: Mapping[str, int]
    time_basis: str = 'host_receive_monotonic'


class ObservationSampler:
    """Join already running components; never opens, closes or commands them.

    Each gripper state consists of sequential register reads. The timestamp is
    after the last reply, so skew bounds do not imply simultaneous exposure,
    simultaneous register values or synchronized controller clocks.
    """
    def __init__(self, robot, grippers, cameras, *, max_skew_s=0.1):
        if isinstance(max_skew_s, bool) or not isinstance(max_skew_s, (float, int)) or not math.isfinite(max_skew_s) or max_skew_s <= 0:
            raise ValueError('max_skew_s must be finite and positive')
        if set(grippers) != {'left', 'right'}:
            raise ValueError('both left and right grippers are required')
        self.robot = robot
        self.grippers = dict(grippers)
        self.cameras = cameras
        self.max_skew_s = max_skew_s

    def sample(self):
        grippers = {side: gripper.read_state() for side, gripper in self.grippers.items()}
        cameras = self.cameras.latest_frameset()
        if cameras is None:
            return None
        if isinstance(cameras, RGBDFrameSet):
            target = cameras.reference_time_ns
        else:
            target = cameras.frames[cameras.reference].received_monotonic_ns
        arms = {side: self.robot.get_state_nearest(arm, target, self.max_skew_s)
                for side, arm in (('left', 'A'), ('right', 'B'))}
        if any(state is None for state in arms.values()):
            return None
        offsets = {**{f'arm.{name}': state.received_monotonic_ns - target for name, state in arms.items()},
                   **{f'gripper.{name}': state.received_monotonic_ns - target for name, state in grippers.items()}}
        if any(abs(skew) > self.max_skew_s * 1e9 for skew in offsets.values()):
            return None
        return Observation(cameras, MappingProxyType(arms), MappingProxyType(grippers), target,
                           MappingProxyType(offsets))

"""Immutable arm and gripper states; time is host reception monotonic, not controller time."""
from dataclasses import dataclass


def same_telemetry_session(before, after) -> bool:
    """A multi-device read must stay on one connected telemetry generation."""
    return (before.get('connected') is True and after.get('connected') is True and
            before.get('generation') is not None and before['generation'] == after.get('generation'))


@dataclass(frozen=True)
class ArmState:
    arm: str
    positions_rad: tuple[float, ...]
    velocities_rad_s: tuple[float, ...]
    frame_serial: int
    mode: int
    error_code: int
    received_monotonic_ns: int


@dataclass(frozen=True)
class GripperState:
    position_raw: int
    initialization_state: int
    grasp_state: int
    received_monotonic_ns: int

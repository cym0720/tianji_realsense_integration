"""Immutable per-arm state; time is host reception monotonic, not controller time."""
from dataclasses import dataclass


@dataclass(frozen=True)
class ArmState:
    arm: str
    positions_rad: tuple[float, ...]
    velocities_rad_s: tuple[float, ...]
    frame_serial: int
    mode: int
    error_code: int
    received_monotonic_ns: int

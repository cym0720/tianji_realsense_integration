"""Explicit calibration between framework opening and DH raw position."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class OpeningCalibration:
    closed_raw: int
    open_raw: int

    def __post_init__(self):
        if any(type(v) is not int or not 0 <= v <= 1000 for v in (self.closed_raw, self.open_raw)) or self.closed_raw == self.open_raw:
            raise ValueError("closed_raw and open_raw must be distinct integers in 0..1000")

    def to_raw(self, opening):
        if isinstance(opening, bool) or not isinstance(opening, (int, float)) or not math.isfinite(opening) or not 0 <= opening <= 1:
            raise ValueError("opening must be finite and within 0..1")
        return round(self.closed_raw + opening * (self.open_raw - self.closed_raw))

    def from_raw(self, raw):
        if type(raw) is not int or not min(self.closed_raw, self.open_raw) <= raw <= max(self.closed_raw, self.open_raw):
            raise ValueError("raw position is outside verified opening calibration")
        return (raw - self.closed_raw) / (self.open_raw - self.closed_raw)


class OpeningAdapter:
    """Framework-neutral 0=closed, 1=open interface for later robot adapters."""
    def __init__(self, gripper, calibration: OpeningCalibration):
        self.gripper = gripper
        self.calibration = calibration

    def get_opening(self):
        state = self.gripper.read_state()
        return self.calibration.from_raw(state.position_raw), state

    def command_opening(self, value):
        self.gripper.set_position(self.calibration.to_raw(value))

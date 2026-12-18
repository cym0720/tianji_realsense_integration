"""Explicit model and bus configuration; control is read-only by default."""
from dataclasses import dataclass
from pathlib import Path
import math
import yaml


@dataclass(frozen=True)
class DHGripperConfig:
    model: str
    port: str
    slave_id: int
    baudrate: int
    timeout_s: float = 0.3
    read_only: bool = True
    # Values must come from the specific gripper manual and installation.
    force_range: tuple[int, int] | None = None
    speed_range: tuple[int, int] | None = None

    def __post_init__(self):
        if self.model not in ("PGC", "PGE", "PGI", "CGC", "AG95_MB", "AG-160-95", "AG-105-145"):
            raise ValueError("Unsupported or unspecified DH Modbus model")
        if not isinstance(self.port, str) or not self.port.strip():
            raise ValueError("serial port must be specified")
        if type(self.slave_id) is not int or not 1 <= self.slave_id <= 247:
            raise ValueError("slave_id must be 1..247")
        if type(self.baudrate) is not int or self.baudrate <= 0:
            raise ValueError("baudrate must be a positive integer")
        if isinstance(self.timeout_s, bool) or not isinstance(self.timeout_s, (int, float)) or not math.isfinite(self.timeout_s) or self.timeout_s <= 0:
            raise ValueError("timeout_s must be finite and positive")
        if type(self.read_only) is not bool:
            raise ValueError("read_only must be boolean")
        for name in ("force_range", "speed_range"):
            bounds = getattr(self, name)
            if bounds is not None and (not isinstance(bounds, (list, tuple)) or len(bounds) != 2 or any(type(v) is not int for v in bounds) or not 0 <= bounds[0] <= bounds[1] <= 65535):
                raise ValueError(f"{name} must be an increasing pair of register values")
        if self.model in ("AG-160-95", "AG-105-145"):
            if self.force_range is not None and not 20 <= self.force_range[0] <= self.force_range[1] <= 100:
                raise ValueError("AG force_range must be within 20..100 percent")
            if self.speed_range is not None:
                raise ValueError("AG manual V2.5 does not specify a speed register")


def load_dh_config(path: str | Path) -> DHGripperConfig:
    with open(path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError("gripper configuration must be a mapping")
    return DHGripperConfig(**data)

"""Validated robot connection settings; no assumed joint limits or poses."""
from dataclasses import dataclass, field
from ipaddress import IPv4Address
from pathlib import Path
from typing import Mapping
import math
import yaml
from ...logging_config import LoggingConfig


@dataclass(frozen=True)
class TianjiConfig:
    ip: str
    arms: tuple[str, ...] = ("A", "B")
    poll_hz: float = 50.0
    state_buffer_size: int = 128
    connect_timeout_s: float = 3.0
    max_state_age_s: float = 0.2
    read_only: bool = True
    # Each arm's seven (min, max) position limits, radians, supplied after verification.
    joint_limits_rad: Mapping[str, tuple[tuple[float, float], ...]] = field(default_factory=dict)
    speed_percent: int | None = None
    acceleration_percent: int | None = None
    tolerance_rad: float = 0.01
    motion_timeout_s: float = 15.0
    # Both settings belong to the host playback client, not the robot SDK.
    control_port: int = 5762
    playback_max_speed_deg_s: float = 0.5
    logging: LoggingConfig = field(default_factory=LoggingConfig)

    def __post_init__(self):
        IPv4Address(self.ip)
        if not self.arms or len(set(self.arms)) != len(self.arms) or any(a not in ("A", "B") for a in self.arms):
            raise ValueError("arms must contain unique A and/or B")
        for name in ("poll_hz", "connect_timeout_s", "max_state_age_s", "tolerance_rad", "motion_timeout_s"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if type(self.state_buffer_size) is not int or not 1 <= self.state_buffer_size <= 100000:
            raise ValueError("state_buffer_size must be an integer between 1 and 100000")
        if self.poll_hz > 1000:
            raise ValueError("poll_hz cannot exceed 1000")
        if type(self.control_port) is not int or not 1 <= self.control_port <= 65535:
            raise ValueError("control_port must be in 1..65535")
        if (isinstance(self.playback_max_speed_deg_s, bool) or
                not isinstance(self.playback_max_speed_deg_s, (int, float)) or
                not math.isfinite(self.playback_max_speed_deg_s) or
                not 0 < self.playback_max_speed_deg_s <= 4):
            raise ValueError("playback_max_speed_deg_s must be greater than 0 and at most 4")
        if type(self.read_only) is not bool:
            raise ValueError("read_only must be boolean")
        if set(self.joint_limits_rad) - set(self.arms):
            raise ValueError("joint limits provided for an unconfigured arm")
        for arm, limits in self.joint_limits_rad.items():
            if len(limits) != 7 or any(len(p) != 2 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in p) or p[0] >= p[1] for p in limits):
                raise ValueError(f"{arm} must have seven finite increasing joint limit pairs")
        for name in ("speed_percent", "acceleration_percent"):
            value = getattr(self, name)
            if value is not None and (type(value) is not int or not 1 <= value <= 100):
                raise ValueError(f"{name} must be an integer between 1 and 100")


def load_tianji_config(path: str | Path) -> TianjiConfig:
    with open(path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError("Tianji configuration must be a mapping")
    if "logging" in data:
        if not isinstance(data["logging"], dict):
            raise ValueError("logging must be a mapping")
        data["logging"] = LoggingConfig(**data["logging"])
    if "arms" in data:
        data["arms"] = tuple(data["arms"])
    if "joint_limits_rad" in data:
        data["joint_limits_rad"] = {arm: tuple(tuple(p) for p in pairs) for arm, pairs in (data["joint_limits_rad"] or {}).items()}
    return TianjiConfig(**data)

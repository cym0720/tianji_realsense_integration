"""Versioned, read-only controller snapshots, independent of transport."""
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Mapping
import math


@dataclass(frozen=True)
class ArmTelemetry:
    positions_rad: tuple[float, ...]
    velocities_rad_s: tuple[float, ...]
    frame_serial: int
    mode: int
    error_code: int
    controller_receive_ns: int


@dataclass(frozen=True)
class GripperTelemetry:
    position_raw: int
    initialization_state: int
    grasp_state: int
    controller_receive_ns: int

    @property
    def initialized(self) -> bool:
        return self.initialization_state == 1


@dataclass(frozen=True)
class ControllerSnapshot:
    sequence: int
    controller_send_ns: int
    arms: Mapping[str, ArmTelemetry | None]
    grippers: Mapping[str, GripperTelemetry | None]
    host_receive_ns: int
    connection_generation: int
    gripper_init_barriers: Mapping[str, int] = field(default_factory=lambda: MappingProxyType({}))

    host_parse_ns: int | None = None

    def gripper_is_usable(self, side: str, max_age_ns: int) -> bool:
        if not self.device_is_fresh('grippers', side, max_age_ns):
            return False
        value = self.grippers[side]
        return (value is not None and value.initialized and
                value.controller_receive_ns > self.gripper_init_barriers.get(side, -1))

    def device_is_fresh(self, group: str, side: str, max_age_ns: int) -> bool:
        """Check age at controller send time, not network delay or exposure time."""
        if group not in ("arms", "grippers") or side not in ("left", "right"):
            raise ValueError("unknown telemetry group or side")
        _integer(max_age_ns, "max_age_ns")
        value = getattr(self, group)[side]
        return value is not None and self.controller_send_ns - value.controller_receive_ns <= max_age_ns


def _integer(value, name, minimum=0):
    if type(value) is not int or value < minimum:
        raise ValueError(f"{name} must be an integer >= {minimum}")
    return value


def _vector(value, name):
    if not isinstance(value, list) or len(value) != 7:
        raise ValueError(f"{name} must have seven elements")
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value):
        raise ValueError(f"{name} must contain finite numbers")
    return tuple(float(v) for v in value)


def _arm(value):
    if value is None:
        return None
    if not isinstance(value, dict):
        raise ValueError("arm must be an object or null")
    # A numeric serial outside the hardware counter range is a missing arm
    # reading, not a new frame. Keep the valid peer from the same envelope.
    serial = value.get("frame_serial")
    if type(serial) is int and not 0 <= serial < 1_000_000:
        return None
    return ArmTelemetry(_vector(value.get("positions_rad"), "positions_rad"),
                        _vector(value.get("velocities_rad_s"), "velocities_rad_s"),
                        _integer(serial, "frame_serial"),
                        _integer(value.get("mode"), "mode"),
                        _integer(value.get("error_code"), "error_code"),
                        _integer(value.get("controller_receive_ns"), "controller_receive_ns"))


def _gripper(value):
    if value is None:
        return None
    if not isinstance(value, dict):
        raise ValueError("gripper must be an object or null")
    position = _integer(value.get("position_raw"), "position_raw")
    if position > 1000:
        raise ValueError("position_raw must be in 0..1000")
    return GripperTelemetry(position, _integer(value.get("initialization_state"), "initialization_state"),
                            _integer(value.get("grasp_state"), "grasp_state"),
                            _integer(value.get("controller_receive_ns"), "controller_receive_ns"))


def parse_snapshot(message, host_receive_ns, connection_generation):
    """Validate version 1; null means missing and timestamps remain clock-domain specific."""
    if (not isinstance(message, dict) or type(message.get("version")) is not int or
            message.get("version") != 1 or message.get("type") != "status"):
        raise ValueError("unsupported controller snapshot")
    sequence = _integer(message.get("sequence"), "sequence")
    sent = _integer(message.get("controller_send_ns"), "controller_send_ns")
    host = _integer(host_receive_ns, "host_receive_ns")
    generation = _integer(connection_generation, "connection_generation", 1)
    def parse_group(name, parser):
        group = message.get(name)
        if not isinstance(group, dict) or set(group) != {"left", "right"}:
            raise ValueError(f"{name} must contain left and right")
        parsed = {side: parser(value) for side, value in group.items()}
        if any(value is not None and value.controller_receive_ns > sent for value in parsed.values()):
            raise ValueError(f"{name} timestamp exceeds send time")
        return MappingProxyType(parsed)
    return ControllerSnapshot(sequence, sent, parse_group("arms", _arm),
                              parse_group("grippers", _gripper), host, generation)

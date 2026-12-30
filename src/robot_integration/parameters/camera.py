from dataclasses import dataclass
from pathlib import Path
import yaml
import math


@dataclass(frozen=True)
class DepthConfig:
    enabled: bool = False
    width: int = 480
    height: int = 270
    fps: int = 15
    align_to_color: bool = False


@dataclass(frozen=True)
class CameraConfig:
    name: str
    serial: str
    width: int
    height: int
    fps: int
    enable_color: bool = True
    depth: DepthConfig = DepthConfig()
    configure_free_run: bool = True


@dataclass(frozen=True)
class CameraRoles:
    head: str
    hand_left: str
    hand_right: str

    def names(self) -> tuple[str, str, str]:
        return self.head, self.hand_left, self.hand_right


@dataclass(frozen=True)
class Settings:
    cameras: tuple[CameraConfig, ...]
    reference: str
    buffer_size: int = 15
    max_age_ms: float = 100.0
    max_skew_ms: float = 30.0
    read_timeout_ms: int = 2000
    usb_recovery: bool = False
    max_camera_span_ms: float | None = None
    roles: CameraRoles | None = None
    selected_profile: str | None = None
    whole_body_max_age_ms: float = 300.0
    whole_body_max_skew_ms: float = 100.0

    def trial_names(self, explicit=None) -> tuple[str, str, str]:
        """Resolve head/left/right without guessing from discovery order."""
        configured = self.roles.names() if self.roles else None
        if explicit is not None and configured and tuple(explicit) != configured:
            raise ValueError("--roles conflicts with camera configuration")
        names = configured or tuple(explicit or ())
        if len(names) != 3 or len(set(names)) != 3 or set(names) != {c.name for c in self.cameras}:
            raise ValueError("Confirm three camera roles in YAML or supply --roles HEAD LEFT RIGHT")
        return names


def load_settings(path: str | Path, profile: str | None = None) -> Settings:
    """Expand device identities and one profile into validated stream settings."""
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError("Camera configuration must be a mapping")
    roles = None
    if "roles" in data:
        raw = data["roles"]
        if (not isinstance(raw, dict) or set(raw) != {"head", "hand_left", "hand_right"}
                or any(not isinstance(v, str) or not v.strip() for v in raw.values())):
            raise ValueError("roles requires head, hand_left and hand_right device names")
        roles = CameraRoles(**raw)
    if "profiles" in data:
        profiles = data["profiles"]
        selected = profile or data.get("default_profile")
        if not isinstance(profiles, dict) or selected not in profiles:
            raise ValueError(f"Unknown camera profile {selected!r}")
        entry = profiles[selected]
        if not isinstance(entry, dict) or set(entry) - {"defaults", "overrides", "sync"}:
            raise ValueError(f"Invalid profile {selected!r}")
        defaults = entry.get("defaults", {})
        overrides = entry.get("overrides", {})
        devices = data.get("devices")
        if not isinstance(defaults, dict) or not isinstance(overrides, dict) or not isinstance(devices, list):
            raise ValueError("Profile defaults, overrides and devices have invalid types")
        if any(not isinstance(d, dict) or set(d) != {"name", "serial"} for d in devices):
            raise ValueError("Each device must contain only name and serial")
        if set(overrides) - {d["name"] for d in devices}:
            raise ValueError("Profile overrides refer to an unknown camera")
        cameras = []
        for device in devices:
            override = overrides.get(device["name"], {})
            if not isinstance(override, dict) or set(override) & {"name", "serial"} or set(defaults) & {"name", "serial"}:
                raise ValueError("Profile cannot override device identity")
            merged = {**defaults, **override, **device}
            if "depth" in defaults or "depth" in override:
                merged["depth"] = {**defaults.get("depth", {}), **override.get("depth", {})}
            cameras.append(merged)
        data = {"cameras": cameras, "sync": {**data.get("sync", {}), **entry.get("sync", {})}}
    else:
        raise ValueError("Camera configuration requires devices and profiles")
    cameras = tuple(
        CameraConfig(**{**c, "depth": DepthConfig(**c.get("depth", {}))})
        for c in data["cameras"]
    )
    sync = data["sync"]
    if set(sync) & {"roles", "selected_profile"}:
        raise ValueError("roles must be top-level, not a sync or profile setting")
    settings = Settings(cameras=cameras, roles=roles, selected_profile=selected, **sync)
    if not cameras or any(not c.name or not isinstance(c.serial, str) or not c.serial.strip() or c.serial.startswith("YOUR_") for c in cameras):
        raise ValueError("Every camera must have a name and a real serial number (quoted string)")
    if len({c.name for c in cameras}) != len(cameras) or len({c.serial for c in cameras}) != len(cameras):
        raise ValueError("Camera names and serials must be unique")
    if settings.reference not in {c.name for c in cameras}:
        raise ValueError("Reference camera is not configured")
    if any(any(type(v) is not int or v <= 0 for v in (c.width, c.height, c.fps)) for c in cameras):
        raise ValueError("width, height and fps must be positive integers")
    if any(any(type(v) is not bool for v in (c.enable_color, c.depth.enabled, c.configure_free_run)) for c in cameras):
        raise ValueError("enable_color and depth.enabled must be booleans")
    if any(type(c.depth.align_to_color) is not bool for c in cameras):
        raise ValueError("depth.align_to_color must be a boolean")
    if any(c.depth.align_to_color and (not c.enable_color or not c.depth.enabled) for c in cameras):
        raise ValueError("depth.align_to_color requires both color and depth streams")
    if any(not c.enable_color and not c.depth.enabled for c in cameras):
        raise ValueError("Each camera must enable color, depth, or both")
    if any(any(type(v) is not int or v <= 0 for v in (c.depth.width, c.depth.height, c.depth.fps)) for c in cameras):
        raise ValueError("depth width, height and fps must be positive integers")
    if any(type(v) not in (int, float) or not math.isfinite(v * 1e6) or v < 1e-6
           for v in (settings.whole_body_max_age_ms, settings.whole_body_max_skew_ms)):
        raise ValueError("Invalid whole-body timing threshold")
    if settings.buffer_size < 1 or settings.max_age_ms <= 0 or settings.max_skew_ms < 0:
        raise ValueError("Invalid buffer size or timing threshold")
    if type(settings.read_timeout_ms) is not int or not 1 <= settings.read_timeout_ms <= 10000:
        raise ValueError("read_timeout_ms must be an integer between 1 and 10000")
    if type(settings.usb_recovery) is not bool:
        raise ValueError("usb_recovery must be a boolean")
    span = settings.max_camera_span_ms
    if span is not None and (type(span) not in (int, float) or not math.isfinite(span) or
                             span < 1e-6 or not math.isfinite(span * 1e6)):
        raise ValueError("max_camera_span_ms must be finite and at least one nanosecond")
    if roles is not None:
        settings.trial_names()
    return settings

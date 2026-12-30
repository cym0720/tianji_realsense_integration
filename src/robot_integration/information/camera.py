from dataclasses import dataclass
from typing import Mapping
import numpy as np


@dataclass(frozen=True)
class Frame:
    camera: str
    image: np.ndarray
    number: int
    device_timestamp_ms: float
    timestamp_domain: str
    received_monotonic_ns: int
    generation: int
    format: str = "rgb8"
    data_epoch: int = 0


@dataclass(frozen=True)
class FrameSet:
    reference: str
    frames: Mapping[str, Frame]
    skew_ns: Mapping[str, int]
    # Skews use host reception times, not exposure times.
    time_basis: str = "host_receive_monotonic"


@dataclass(frozen=True)
class DepthFrame:
    """Z16 depth: metres = image * depth_scale_m; zero means invalid.

    aligned_to is None for native depth or "color" after SDK spatial alignment.
    """
    camera: str
    image: np.ndarray
    number: int
    device_timestamp_ms: float
    timestamp_domain: str
    received_monotonic_ns: int
    generation: int
    depth_scale_m: float
    format: str = "z16"
    aligned_to: str | None = None
    data_epoch: int = 0

    def to_meters(self) -> np.ndarray:
        """Return an independent float32 metre image; invalid pixels remain zero."""
        return self.image.astype(np.float32) * np.float32(self.depth_scale_m)


@dataclass(frozen=True)
class DepthFrameSet:
    reference: str
    frames: Mapping[str, DepthFrame]
    skew_ns: Mapping[str, int]
    time_basis: str = "host_receive_monotonic"


@dataclass(frozen=True)
class CameraSamples:
    """Streams returned together by one SDK read; either stream may be missing."""
    color: Frame | None = None
    depth: DepthFrame | None = None


@dataclass(frozen=True)
class RGBDFrame:
    """A color and depth image matched in time; inspect depth.aligned_to."""
    color: Frame
    depth: DepthFrame


@dataclass(frozen=True)
class RGBDFrameSet:
    reference: str
    reference_time_ns: int
    frames: Mapping[str, RGBDFrame]
    color_skew_ns: Mapping[str, int]
    depth_skew_ns: Mapping[str, int]
    time_basis: str = "host_receive_monotonic"

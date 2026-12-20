"""Compare controller and host observations of the same Tianji frame ID."""
from dataclasses import dataclass
from statistics import median

from .clock_alignment import AffineClockMap


@dataclass(frozen=True)
class FrameAlignmentResult:
    matched: int
    minimum_ns: int
    median_ns: int
    p95_ns: int
    maximum_ns: int


def compare_frame_times(controller_frames, host_frames, clock_map: AffineClockMap):
    """Compare receive times; inputs must cover less than a counter wrap.

    These are software receive/processing timestamps, not encoder sampling
    instants. ID equality is not sufficient across a controller restart.
    """
    controller = {}
    for serial, timestamp in controller_frames:
        if serial in controller:
            raise ValueError('duplicate frame ID: split data on wrap or restart')
        controller[serial] = timestamp
    delays = sorted(host_ns - clock_map.to_host_ns(controller[serial])
                    for serial, host_ns in host_frames if serial in controller)
    if not delays:
        raise ValueError('no matching frames')
    return FrameAlignmentResult(len(delays), delays[0], round(median(delays)),
                                delays[int(.95 * (len(delays)-1))], delays[-1])

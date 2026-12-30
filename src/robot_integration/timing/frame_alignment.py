"""Offline pairing of two software boundaries of the same business frame."""
from collections import defaultdict
from dataclasses import dataclass

from .clock_alignment import AffineClockMap
from .measurement import summarize


@dataclass(frozen=True)
class FrameEvent:
    # Producer identity/boot plus capture segment; split at counter wrap.
    epoch: tuple[str, int]
    sequence: int
    timestamp_ns: int


@dataclass(frozen=True)
class FrameAlignmentResult:
    matched: int
    minimum_ns: int | None
    median_ns: float | None
    p95_ns: float | None
    maximum_ns: int | None
    p99_ns: float | None
    controller_duplicates: int
    host_duplicates: int
    conflicting_ids: tuple[int, ...]
    controller_only: int
    host_only: int
    jitter_ns: dict | None
    mean_ns: float | None = None
    reason: str | None = None
    unmapped_pairs: int = 0


def _index(frames):
    indexed = defaultdict(set)
    duplicates = 0
    for serial, timestamp in frames:
        if (type(serial) is not int or serial < 0 or
                type(timestamp) is not int or timestamp < 0):
            raise ValueError('frame ID and timestamp must be non-negative integers')
        seen = indexed[serial]
        duplicates += timestamp in seen
        seen.add(timestamp)
    return indexed, duplicates


def _compare(controller_frames, host_frames, clock_map):
    controller, controller_duplicates = _index(controller_frames)
    host, host_duplicates = _index(host_frames)
    conflicts = {i for side in (controller, host) for i, stamps in side.items() if len(stamps) != 1}
    ids = sorted(controller.keys() & host.keys() - conflicts)
    delays = ([next(iter(host[i])) - clock_map.to_host_ns(next(iter(controller[i]))) for i in ids]
              if clock_map is not None else [])
    # An ID gap is not an observed transition. Do not bridge gaps or epochs.
    jitter = [abs(b - a) for i, j, a, b in zip(ids, ids[1:], delays, delays[1:]) if j == i + 1]
    stats = summarize(delays) if delays else {}
    return FrameAlignmentResult(len(delays), min(delays, default=None), stats.get('p50'),
                                stats.get('p95'), max(delays, default=None), stats.get('p99'),
                                controller_duplicates, host_duplicates, tuple(sorted(conflicts)),
                                len(controller.keys() - host.keys() - conflicts),
                                len(host.keys() - controller.keys() - conflicts),
                                summarize(jitter) if jitter else None,
                                sum(delays) / len(delays) if delays else None,
                                'missing_clock_map' if clock_map is None else None,
                                len(ids) if clock_map is None else 0)


def compare_frame_times(controller_frames, host_frames, clock_map: AffineClockMap):
    """Compare one explicitly scoped segment with no restart or counter wrap.

    Identical records count once; conflicting IDs contribute no delay. Use
    compare_frame_epochs to retain diagnostics even for a segment with no pairs.
    Timestamps describe software boundaries, not physical sampling or wire time.
    """
    result = _compare(controller_frames, host_frames, clock_map)
    if not result.matched:
        if result.conflicting_ids:
            raise ValueError('frame ID timestamp conflict; no unambiguous pairs')
        raise ValueError('no matching frames')
    return result


def compare_frame_epochs(controller_events, host_events, clock_maps):
    """Pair within explicit epochs; retain diagnostics for unmeasurable segments."""
    sides = []
    for events in (controller_events, host_events):
        grouped = defaultdict(list)
        for event in events:
            epoch = event.epoch
            if (not isinstance(epoch, tuple) or len(epoch) != 2 or
                    not isinstance(epoch[0], str) or not epoch[0] or
                    type(epoch[1]) is not int or epoch[1] < 0):
                raise ValueError('frame epoch must identify a producer and segment')
            grouped[epoch].append((event.sequence, event.timestamp_ns))
        sides.append(grouped)
    controller, host = sides
    epochs = sorted(controller.keys() | host.keys())
    return {epoch: _compare(controller.get(epoch, ()), host.get(epoch, ()), clock_maps.get(epoch))
            for epoch in epochs}

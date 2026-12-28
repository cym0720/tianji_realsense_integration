"""Join read-only controller events with camera receive times on the MD clock."""
from dataclasses import dataclass
from types import MappingProxyType
from collections.abc import Mapping
import time

from .camera import FrameSet, RGBDFrame, RGBDFrameSet
from .controller import ArmTelemetry, GripperTelemetry


@dataclass(frozen=True)
class TimingPoint:
    source_ns: int
    mapped_host_ns: int | None
    host_receive_ns: int
    skew_ns: int
    basis: str
    generation: int
    device_timestamp_ms: float | None = None
    timestamp_domain: str | None = None
    frame_number: int | None = None
    controller_sequence: int | None = None
    controller_send_ns: int | None = None


@dataclass(frozen=True)
class WholeBodyObservation:
    cameras: FrameSet | RGBDFrameSet
    arms: Mapping[str, ArmTelemetry]
    grippers: Mapping[str, GripperTelemetry]
    reference_time_ns: int
    timing: Mapping[str, TimingPoint]
    clock_generation: int
    clock_age_ns: int
    minimum_rtt_ns: int
    fit_residual_ns: int
    time_basis: str = 'controller_event_and_host_receive'


@dataclass(frozen=True)
class SyncResult:
    observation: WholeBodyObservation | None
    reasons: tuple[str, ...] = ()


class WholeBodySynchronizer:
    """Single-consumer, fail-closed join. Does not own or command devices."""

    def __init__(self, status, camera_source, clock, *, cameras,
                 max_skew_ns=100_000_000, max_age_ns=300_000_000):
        if any(type(v) is not int or v <= 0 for v in (max_skew_ns, max_age_ns)):
            raise ValueError('sync limits must be positive integer nanoseconds')
        self.status, self.camera_source, self.clock = status, camera_source, clock
        self.camera_names = frozenset(cameras)
        if len(self.camera_names) != 3:
            raise ValueError('three distinct cameras are required')
        self.max_skew_ns, self.max_age_ns = max_skew_ns, max_age_ns
        self._status_generation = None
        self._not_before_ns = 0
        self._had_status = False
        self._last_frame = None
        self._missing_since_ns = {}

    def sample(self, *, now_ns=None):
        frameset = self.camera_source.latest_frameset()
        history = self.status.get_snapshot_history(max_age_s=self.max_age_ns / 1e9)
        now = time.monotonic_ns() if now_ns is None else now_ns
        if not history:
            if self._had_status:
                self._not_before_ns = now
            return SyncResult(None, ('controller_snapshot_missing',))
        latest = history[-1]
        self._had_status = True
        if latest.connection_generation != self._status_generation:
            if self._status_generation is not None:
                self._not_before_ns = max(self._not_before_ns, latest.host_receive_ns)
            self._status_generation = latest.connection_generation
        if frameset is None or set(frameset.frames) != self.camera_names:
            return SyncResult(None, ('camera_frameset_missing',))
        rgbd = isinstance(frameset, RGBDFrameSet)
        ref = frameset.frames[frameset.reference]
        ref = ref.color if isinstance(ref, RGBDFrame) else ref
        target = ref.received_monotonic_ns
        key = (ref.generation, ref.number, target)
        if key == self._last_frame:
            return SyncResult(None, ('reference_frame_already_emitted',))
        estimate = self.clock.ready_estimate(now, not_before_ns=self._not_before_ns)
        if estimate is None:
            return SyncResult(None, ('clock_not_ready_or_stale',))
        if target < self._not_before_ns:
            return SyncResult(None, ('reference_frame_before_controller_epoch',))
        reasons, timing = [], {}
        for name, frame in frameset.frames.items():
            streams = (('', frame.color), ('.depth', frame.depth)) if rgbd else (('', frame),)
            for suffix, item in streams:
                label = f'camera.{name}{suffix}'
                t = item.received_monotonic_ns
                if not 0 <= now - t <= self.max_age_ns or abs(t - target) > self.max_skew_ns:
                    reasons.append(label)
                timing[label] = TimingPoint(t, None, t, t-target, 'host_receive_monotonic',
                    item.generation, item.device_timestamp_ms, item.timestamp_domain, item.number)

        # Never recover a currently missing side from before its most recent outage.
        groups = {'arms': {}, 'grippers': {}}
        for group, prefix in (('arms', 'arm'), ('grippers', 'gripper')):
            for side in ('left', 'right'):
                label = f'{prefix}.{side}'
                best = None
                seen_sources = set()
                for row in reversed(history):
                    value = getattr(row, group)[side]
                    if value is None or not row.device_is_fresh(group, side, self.max_age_ns):
                        break
                    if row.host_receive_ns < self._not_before_ns:
                        break
                    source = value.controller_receive_ns
                    if source in seen_sources:
                        continue
                    seen_sources.add(source)
                    mapped = estimate.map_event(source)
                    sent = estimate.map_event(row.controller_send_ns)
                    if (mapped is None or sent is None or
                            not -20_000_000 <= row.host_receive_ns - sent <= self.max_age_ns or
                            not 0 <= now - mapped <= self.max_age_ns or
                            abs(mapped - target) > self.max_skew_ns):
                        continue
                    score = (abs(mapped-target), mapped > target)
                    if best is None or score < best[0]:
                        best = (score, value, TimingPoint(source, mapped, row.host_receive_ns,
                            mapped-target, 'controller_event', row.connection_generation,
                            controller_sequence=row.sequence, controller_send_ns=row.controller_send_ns))
                if best is None:
                    reasons.append(label)
                else:
                    groups[group][side], timing[label] = best[1:]
        if reasons:
            return SyncResult(None, tuple(reasons))
        self._last_frame = key
        return SyncResult(WholeBodyObservation(frameset, MappingProxyType(groups['arms']),
            MappingProxyType(groups['grippers']), target, MappingProxyType(timing),
            estimate.generation, now-estimate.last_host_ns, estimate.minimum_rtt_ns,
            estimate.mapping.max_fit_residual_ns))

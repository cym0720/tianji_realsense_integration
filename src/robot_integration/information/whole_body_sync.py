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
    reused: bool = False
    data_epoch: int | None = None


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

    @property
    def non_reused(self) -> bool:
        return bool(self.timing) and not any(point.reused for point in self.timing.values())

    @property
    def business_valid(self) -> bool:
        return (self.non_reused and set(self.arms) == set(self.grippers) == {'left', 'right'} and
                all(arm.error_code == 0 for arm in self.arms.values()) and
                all(grip.initialized for grip in self.grippers.values()))


@dataclass(frozen=True)
class SyncResult:
    observation: WholeBodyObservation | None
    reasons: tuple[str, ...] = ()


class WholeBodySynchronizer:
    """Single-consumer join; causal mode selects events no later than reference.

    A causal camera source must support latest_frameset(strategy='causal').
    Packets must have arrived by the evaluation time, not necessarily by the
    reference event time. This sampler does not own or command any devices.
    """

    def __init__(self, status, camera_source, clock, *, cameras,
                 max_skew_ns=100_000_000, max_age_ns=300_000_000, strategy='nearest',
                 max_camera_span_ns=None):
        limits = (max_skew_ns, max_age_ns) if max_camera_span_ns is None else (
            max_skew_ns, max_age_ns, max_camera_span_ns)
        if any(type(v) is not int or v <= 0 for v in limits):
            raise ValueError('sync limits must be positive integer nanoseconds')
        self.status, self.camera_source, self.clock = status, camera_source, clock
        self.camera_names = frozenset(cameras)
        if len(self.camera_names) != 3:
            raise ValueError('three distinct cameras are required')
        self.max_skew_ns, self.max_age_ns = max_skew_ns, max_age_ns
        self.max_camera_span_ns = max_camera_span_ns
        if strategy not in ('nearest', 'causal'):
            raise ValueError('strategy must be nearest or causal')
        self.strategy = strategy
        self._status_generation = None
        self._not_before_ns = 0
        self._had_status = False
        self.latest_reference_seen = None
        self.last_complete_evaluation = None
        self.last_business_reference = None
        self._committed_devices = {}

    def sample(self, *, now_ns=None):
        frameset = (self.camera_source.latest_frameset(strategy='causal') if self.strategy == 'causal'
                    else self.camera_source.latest_frameset())
        history = self.status.get_snapshot_history(max_age_s=self.max_age_ns / 1e9)
        now = time.monotonic_ns() if now_ns is None else now_ns
        history = tuple(row for row in history if row.host_receive_ns <= now)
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
            details = getattr(self.camera_source, 'data_discontinuities', lambda: ())()
            return SyncResult(None, ('camera_frameset_missing', *details))
        rgbd = isinstance(frameset, RGBDFrameSet)
        ref = frameset.frames[frameset.reference]
        ref = ref.color if isinstance(ref, RGBDFrame) else ref
        target = ref.received_monotonic_ns
        key = (frameset.reference, ref.generation, ref.data_epoch, ref.number)
        self.latest_reference_seen = key
        previous_reference = self.last_complete_evaluation
        if (previous_reference is not None and key[0] == previous_reference[0] and
                key[1:] <= previous_reference[1:]):
            return SyncResult(None, ('reference_frame_already_emitted',))
        estimate = self.clock.ready_estimate(now, not_before_ns=self._not_before_ns)
        if estimate is None:
            return SyncResult(None, ('clock_not_ready_or_stale',))
        if target < self._not_before_ns:
            return SyncResult(None, ('reference_frame_before_controller_epoch',))
        reasons, timing, keys = [], {}, {}
        for name, frame in frameset.frames.items():
            streams = (('', frame.color), ('.depth', frame.depth)) if rgbd else (('', frame),)
            for suffix, item in streams:
                label = f'camera.{name}{suffix}'
                t = item.received_monotonic_ns
                if (not 0 <= now - t <= self.max_age_ns or abs(t - target) > self.max_skew_ns or
                        (self.strategy == 'causal' and t > target)):
                    reasons.append(label)
                keys[label] = (item.generation, item.data_epoch, item.number)
                timing[label] = TimingPoint(t, None, t, t-target, 'host_receive_monotonic',
                    item.generation, item.device_timestamp_ms, item.timestamp_domain, item.number,
                    reused=label in self._committed_devices and keys[label] <= self._committed_devices[label],
                    data_epoch=item.data_epoch)

        if self.max_camera_span_ns is not None:
            earliest = min(timing, key=lambda name: timing[name].host_receive_ns)
            latest_camera = max(timing, key=lambda name: timing[name].host_receive_ns)
            if timing[latest_camera].host_receive_ns - timing[earliest].host_receive_ns > self.max_camera_span_ns:
                reasons.append(f'camera_group_span:{earliest}:{latest_camera}')

        # Never recover a currently missing side from before its most recent outage.
        groups = {'arms': {}, 'grippers': {}}
        for group, prefix in (('arms', 'arm'), ('grippers', 'gripper')):
            for side in ('left', 'right'):
                label = f'{prefix}.{side}'
                best = None
                first_delivery = {}
                boundary = latest.gripper_init_barriers.get(side, -1) if group == 'grippers' else -1
                if group == 'grippers':
                    # Also support independent/replayed snapshot sources without client annotations.
                    for row in reversed(history):
                        if row.connection_generation != latest.connection_generation:
                            break
                        grip = row.grippers[side]
                        if grip is not None and not grip.initialized:
                            boundary = max(boundary, row.controller_send_ns)
                            break
                for row in reversed(history):
                    value = getattr(row, group)[side]
                    if row.host_receive_ns < self._not_before_ns or row.connection_generation != latest.connection_generation:
                        break
                    if row.controller_send_ns <= boundary or value is None or not row.device_is_fresh(group, side, self.max_age_ns):
                        break
                    if group == 'arms' and value.error_code != 0:
                        break
                    if value.controller_receive_ns <= boundary:
                        continue
                    source = value.controller_receive_ns
                    first_delivery[(source, getattr(value, 'frame_serial', None))] = (row, value)
                # Keep the first observed delivery of each source sample,
                # but only within its current contiguous valid interval.
                for row, value in first_delivery.values():
                    source = value.controller_receive_ns
                    mapped = estimate.map_event(source)
                    sent = estimate.map_event(row.controller_send_ns)
                    if (mapped is None or sent is None or
                            not -20_000_000 <= row.host_receive_ns - sent <= self.max_age_ns or
                            not 0 <= now - mapped <= self.max_age_ns or
                            abs(mapped - target) > self.max_skew_ns or
                            (self.strategy == 'causal' and mapped > target)):
                        continue
                    serial = getattr(value, 'frame_serial', None)
                    identity = (row.connection_generation, serial if serial is not None else source)
                    previous = self._committed_devices.get(label)
                    reused = False
                    if previous is not None and identity[0] == previous[0]:
                        if serial is None:
                            reused = source <= previous[1]
                        else:
                            reused = not 0 < (serial - previous[1]) % 1_000_000 < 500_000
                    score = (abs(mapped-target), mapped > target)
                    if best is None or score < best[0]:
                        best = (score, value, TimingPoint(source, mapped, row.host_receive_ns,
                            mapped-target, 'controller_event', row.connection_generation,
                            controller_sequence=row.sequence, controller_send_ns=row.controller_send_ns,
                            reused=reused), identity)
                if best is None:
                    reasons.append(label)
                else:
                    groups[group][side], timing[label], keys[label] = best[1:]
        if reasons:
            return SyncResult(None, tuple(reasons))
        self.last_complete_evaluation = key
        observation = WholeBodyObservation(frameset, MappingProxyType(groups['arms']),
            MappingProxyType(groups['grippers']), target, MappingProxyType(timing),
            estimate.generation, now-estimate.last_host_ns, estimate.minimum_rtt_ns,
            estimate.mapping.max_fit_residual_ns)
        if observation.business_valid:
            self._committed_devices.update(keys)
            self.last_business_reference = key
        return SyncResult(observation)

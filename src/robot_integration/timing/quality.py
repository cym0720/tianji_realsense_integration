"""Explicit, hysteretic health state for clock exchanges."""
from dataclasses import dataclass
from enum import Enum
import math


class ClockState(str, Enum):
    DISCONNECTED = 'disconnected'
    SAMPLING = 'sampling'
    READY = 'ready'
    DEGRADED = 'degraded'
    STALE = 'stale'


@dataclass(frozen=True)
class ClockHealth:
    state: ClockState
    generation: int
    reason: str
    good_count: int
    bad_count: int


class ClockQuality:
    """Track quality independently of transport; callers own sample timing."""
    def __init__(self, *, ready_count=5, degraded_count=3, stale_ns=2_000_000_000,
                 max_rtt_ns=20_000_000, max_residual_ns=10_000_000,
                 min_rate=.99, max_rate=1.01):
        if any(type(v) is not int or v <= 0 for v in (ready_count, degraded_count, stale_ns, max_rtt_ns, max_residual_ns)):
            raise ValueError('invalid clock quality thresholds')
        if not 0 < min_rate <= max_rate or not math.isfinite(max_rate):
            raise ValueError('invalid clock rate bounds')
        self.ready_count, self.degraded_count = ready_count, degraded_count
        self.stale_ns, self.max_rtt_ns, self.max_residual_ns = stale_ns, max_rtt_ns, max_residual_ns
        self.min_rate, self.max_rate = min_rate, max_rate
        self.state, self.generation, self.reason = ClockState.DISCONNECTED, 0, 'initial'
        self.good_count = self.bad_count = 0
        self.last_good_ns = None

    def connected(self):
        self.generation += 1
        self.state, self.reason = ClockState.SAMPLING, 'connected'
        self.good_count = self.bad_count = 0
        self.last_good_ns = None

    def disconnected(self):
        self.state, self.reason = ClockState.DISCONNECTED, 'disconnected'
        self.good_count = self.bad_count = 0
        self.last_good_ns = None

    def accepts(self, estimate):
        if estimate is None:
            return False
        mapping = estimate.mapping
        return (mapping.max_fit_residual_ns <= self.max_residual_ns and
                math.isfinite(mapping.host_ns_per_controller_ns) and
                self.min_rate <= mapping.host_ns_per_controller_ns <= self.max_rate)

    def observe(self, now_ns, rtt_ns, estimate):
        if self.state == ClockState.DISCONNECTED:
            raise RuntimeError('clock connection is not active')
        if type(now_ns) is not int or type(rtt_ns) is not int or now_ns < 0 or rtt_ns < 0:
            raise ValueError('invalid sample time')
        if self.last_good_ns is not None and now_ns < self.last_good_ns:
            self.disconnected()
            return self.health()
        good = rtt_ns <= self.max_rtt_ns and self.accepts(estimate)
        if good:
            self.last_good_ns = now_ns
            self.good_count += 1
            self.bad_count = 0
            if self.good_count >= self.ready_count:
                self.state, self.reason = ClockState.READY, 'quality_verified'
            elif self.state in (ClockState.STALE, ClockState.DEGRADED):
                self.reason = 'recovering'
        else:
            self.good_count = 0
            self.bad_count += 1
            if self.state == ClockState.READY and self.bad_count >= self.degraded_count:
                self.state, self.reason = ClockState.DEGRADED, 'quality_failed'
        return self.check(now_ns)

    def check(self, now_ns):
        if self.last_good_ns is not None and (now_ns < self.last_good_ns or now_ns - self.last_good_ns > self.stale_ns):
            self.state, self.reason = ClockState.STALE, 'sample_expired'
            self.good_count = 0
        return self.health()

    def health(self):
        return ClockHealth(self.state, self.generation, self.reason, self.good_count, self.bad_count)

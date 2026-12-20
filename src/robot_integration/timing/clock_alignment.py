"""Four-timestamp exchange in monotonic clock domains.

Offsets map controller time into the acquisition host's monotonic domain.
Without network symmetry, the midpoint is an estimate, not ground truth.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class ClockExchange:
    host_send_ns: int
    controller_receive_ns: int
    controller_send_ns: int
    host_receive_ns: int

    def __post_init__(self):
        values = (self.host_send_ns, self.controller_receive_ns, self.controller_send_ns, self.host_receive_ns)
        if any(type(v) is not int or v < 0 for v in values):
            raise ValueError('timestamps must be nonnegative integer nanoseconds')
        if self.host_receive_ns < self.host_send_ns or self.controller_send_ns < self.controller_receive_ns:
            raise ValueError('timestamps must be ordered in each clock domain')
        if self.network_rtt_ns < 0:
            raise ValueError('remote processing exceeds host round trip')

    @property
    def network_rtt_ns(self):
        return (self.host_receive_ns - self.host_send_ns) - (self.controller_send_ns - self.controller_receive_ns)

    @property
    def offset_ns(self):
        return ((self.host_send_ns - self.controller_receive_ns) +
                (self.host_receive_ns - self.controller_send_ns)) // 2

    @property
    def uncertainty_ns(self):
        return (self.network_rtt_ns + 1) // 2

    def to_host_ns(self, controller_monotonic_ns):
        return controller_monotonic_ns + self.offset_ns


def best_exchange(exchanges):
    """Use the smallest network round trip; this does not remove path bias."""
    if not exchanges:
        raise ValueError('at least one clock exchange is required')
    return min(exchanges, key=lambda sample: sample.network_rtt_ns)


@dataclass(frozen=True)
class AffineClockMap:
    controller_origin_ns: int
    host_origin_ns: int
    host_ns_per_controller_ns: float
    max_fit_residual_ns: int
    samples_used: int

    def to_host_ns(self, controller_monotonic_ns):
        return self.host_origin_ns + round((controller_monotonic_ns - self.controller_origin_ns) * self.host_ns_per_controller_ns)


def fit_clock_map(exchanges):
    """Fit a local linear map using low-round-trip midpoint observations.

    The residual is a fit diagnostic, not a physical synchronization accuracy
    guarantee. Network asymmetry and clock rate changes remain unobserved.
    """
    if len(exchanges) < 3:
        raise ValueError('at least three samples required')
    minimum = min(s.network_rtt_ns for s in exchanges)
    usable = [s for s in exchanges if s.network_rtt_ns <= minimum * 3 + 1_000_000]
    if len(usable) < 3:
        raise ValueError('too few low-latency samples')
    x0 = (usable[0].controller_receive_ns + usable[0].controller_send_ns) // 2
    y0 = (usable[0].host_send_ns + usable[0].host_receive_ns) // 2
    points = [(((s.controller_receive_ns + s.controller_send_ns) // 2) - x0,
               ((s.host_send_ns + s.host_receive_ns) // 2) - y0) for s in usable]
    mx = sum(x for x, _ in points) / len(points)
    my = sum(y for _, y in points) / len(points)
    variance = sum((x - mx) ** 2 for x, _ in points)
    if variance == 0:
        raise ValueError('clock samples have no time span')
    slope = sum((x - mx) * (y - my) for x, y in points) / variance
    if slope <= 0:
        raise ValueError('invalid relative clock rate')
    origin = y0 + round(my - slope * mx)
    residual = max(abs(y0 + y - (origin + slope * x)) for x, y in points)
    return AffineClockMap(x0, origin, slope, round(residual), len(points))

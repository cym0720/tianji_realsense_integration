from types import SimpleNamespace
import pytest
from robot_integration.timing.quality import ClockQuality, ClockState


def estimate(rate=1., residual=100):
    return SimpleNamespace(mapping=SimpleNamespace(host_ns_per_controller_ns=rate, max_fit_residual_ns=residual))


def test_hysteresis_stale_and_reconnect():
    q = ClockQuality(ready_count=3, degraded_count=2, stale_ns=10)
    q.connected()
    for t in (1, 2): assert q.observe(t, 100, estimate()).state == ClockState.SAMPLING
    assert q.observe(3, 100, estimate()).state == ClockState.READY
    assert q.observe(4, 30_000_000, estimate()).state == ClockState.READY
    assert q.observe(5, 30_000_000, estimate()).state == ClockState.DEGRADED
    assert q.check(14).state == ClockState.STALE
    for t in (15, 16, 17): h = q.observe(t, 100, estimate())
    assert h.state == ClockState.READY
    q.disconnected(); assert q.health().state == ClockState.DISCONNECTED
    q.connected(); assert q.health().generation == 2


def test_bad_rate_never_ready():
    q=ClockQuality(ready_count=2); q.connected()
    for t in range(10): q.observe(t, 10, estimate(.9))
    assert q.health().state == ClockState.SAMPLING
    q.disconnected()
    with pytest.raises(RuntimeError): q.observe(11, 10, estimate())

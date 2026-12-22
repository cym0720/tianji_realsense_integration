from robot_integration.timing.clock_alignment import ClockExchange
from robot_integration.timing.live_clock import LiveClock, ClockMonitor


def exchange(index, rate=.9):
    controller = 2_000_000_000 + index * 200_000_000
    host = 1_000_000_000 + round(index * 200_000_000 * rate)
    return ClockExchange(host-1000, controller, controller, host+1000)


def test_live_clock_tracks_drift_and_expires():
    clock = LiveClock(min_samples=4, min_span_ns=400_000_000, max_age_ns=500_000_000)
    for i in range(6): clock.add(exchange(i))
    last = exchange(5)
    estimate = clock.estimate(last.host_receive_ns)
    assert estimate is not None and abs(estimate.mapping.host_ns_per_controller_ns-.9) < 1e-8
    assert clock.map_event(exchange(4).controller_receive_ns, last.host_receive_ns) is not None
    assert clock.estimate(last.host_receive_ns+500_000_001) is None
    assert clock.map_event(last.controller_receive_ns+500_000_001, last.host_receive_ns) is None


def test_live_clock_rejects_reboot_gap_and_non_linear_data():
    clock = LiveClock(min_samples=4, min_span_ns=400_000_000, max_age_ns=500_000_000, max_residual_ns=1000)
    for i in range(6): clock.add(exchange(i))
    clock.add(exchange(0))  # Controller clock went backwards: discard old epoch.
    assert clock.estimate(exchange(0).host_receive_ns) is None
    for i in range(1, 6):
        sample = exchange(i, rate=.5 if i == 4 else .9)
        clock.add(sample)
    assert clock.estimate(exchange(5).host_receive_ns) is None


def test_monitor_starts_collects_and_stops():
    import time
    class Session:
        closed = False
        def open(self): pass
        def exchange(self, timeout_s):
            now = time.monotonic_ns()
            return ClockExchange(now, now + 1_000_000_000, now + 1_000_000_000, now + 1000)
        def close(self): self.closed = True
    session = Session()
    tracker = LiveClock(min_samples=4, min_span_ns=40_000_000, max_residual_ns=1_000_000)
    monitor = ClockMonitor(lambda: session, tracker=tracker, interval_s=.02)
    try:
        monitor.start()
        assert monitor.wait_ready(2)
    finally:
        monitor.stop()
    assert session.closed


def test_monitor_reconnects_closes_failed_session_and_discards_old_mapping():
    import time

    class Session:
        def __init__(self, fail):
            self.fail = fail
            self.closed = False
            self.calls = 0
        def open(self): pass
        def exchange(self, timeout_s):
            self.calls += 1
            if self.fail:
                raise RuntimeError("link lost")
            now = time.monotonic_ns()
            return ClockExchange(now, now + 1_000_000_000, now + 1_000_000_000, now + 1000)
        def close(self): self.closed = True

    sessions = [Session(True), Session(False)]
    tracker = LiveClock(min_samples=4, min_span_ns=1, max_residual_ns=1_000_000)
    # Seed a valid prior-connection estimate; it must be invalidated on failure.
    for i in range(4):
        tracker.add(exchange(i))
    monitor = ClockMonitor(lambda: sessions.pop(0), tracker=tracker, interval_s=.02)
    try:
        monitor.start()
        deadline = time.monotonic() + 2
        while not sessions and not monitor._stop.is_set() and time.monotonic() < deadline:
            time.sleep(.005)
        # First failure clears the seeded map before a replacement connection
        # can build a fresh estimate.
        while monitor.last_error is None and time.monotonic() < deadline:
            time.sleep(.005)
        assert monitor.last_error == "link lost"
        assert tracker.estimate(time.monotonic_ns()) is None
        assert monitor.wait_ready(2)
    finally:
        monitor.stop()
    assert sessions == []


def test_monitor_stop_interrupts_reconnect_backoff_and_closes_session():
    class Session:
        def __init__(self): self.closed = False
        def open(self): pass
        def exchange(self, timeout_s): raise RuntimeError("offline")
        def close(self): self.closed = True

    made = []
    def factory():
        session = Session()
        made.append(session)
        return session

    monitor = ClockMonitor(factory)
    monitor._RECONNECT_INITIAL_DELAY_S = 10
    monitor.start()
    deadline = __import__("time").monotonic() + 1
    while not made and __import__("time").monotonic() < deadline:
        __import__("time").sleep(.005)
    monitor.stop()
    assert made and made[0].closed
    assert len(made) == 1

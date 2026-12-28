"""Freshness-checked controller clock mappings for streaming observations."""
from collections import deque
from dataclasses import dataclass, replace
import threading
import time

from .clock_alignment import fit_clock_map
from .quality import ClockQuality, ClockState


@dataclass(frozen=True)
class ClockEstimate:
    mapping: object
    last_host_ns: int
    last_controller_ns: int
    minimum_rtt_ns: int
    generation: int = 0
    max_event_distance_ns: int = 2_000_000_000

    def map_event(self, controller_ns):
        if abs(controller_ns - self.last_controller_ns) > self.max_event_distance_ns:
            return None
        return self.mapping.to_host_ns(controller_ns)


class LiveClock:
    """Fit a bounded rolling window and refuse stale or discontinuous maps.

    This estimates a clock relationship, not the sensor acquisition time or
    network asymmetry. Caller must supply four-timestamp exchanges continuously.
    """
    def __init__(self, *, capacity=60, min_samples=8, min_span_ns=500_000_000,
                 max_age_ns=2_000_000_000, max_residual_ns=10_000_000):
        if type(capacity) is not int or type(min_samples) is not int or not 3 <= min_samples <= capacity:
            raise ValueError('invalid clock sample window')
        if any(type(v) is not int or v <= 0 for v in (min_span_ns, max_age_ns, max_residual_ns)):
            raise ValueError('clock limits must be positive integer nanoseconds')
        self._samples = deque(maxlen=capacity)
        self._min_samples, self._min_span_ns = min_samples, min_span_ns
        self._max_age_ns, self._max_residual_ns = max_age_ns, max_residual_ns
        self._lock = threading.Lock()

    def add(self, sample):
        with self._lock:
            reset = False
            if self._samples:
                last = self._samples[-1]
                if (sample.controller_receive_ns <= last.controller_receive_ns or
                    sample.host_send_ns <= last.host_send_ns or
                    sample.host_send_ns - last.host_receive_ns > self._max_age_ns):
                    self._samples.clear()
                    reset = True
            self._samples.append(sample)
            return reset

    def clear(self):
        """Discard every exchange so no mapping from an old session survives."""
        with self._lock:
            self._samples.clear()

    def estimate(self, host_now_ns, *, not_before_ns=0):
        with self._lock:
            samples = [s for s in self._samples if s.host_send_ns >= not_before_ns]
        if len(samples) < self._min_samples:
            return None
        age = host_now_ns - samples[-1].host_receive_ns
        span = samples[-1].controller_receive_ns - samples[0].controller_receive_ns
        if age < 0 or age > self._max_age_ns or span < self._min_span_ns:
            return None
        try:
            mapping = fit_clock_map(samples)
        except ValueError:
            return None
        if mapping.max_fit_residual_ns > self._max_residual_ns:
            return None
        return ClockEstimate(mapping, samples[-1].host_receive_ns,
                             samples[-1].controller_send_ns,
                             min(s.network_rtt_ns for s in samples),
                             max_event_distance_ns=self._max_age_ns)

    def map_event(self, controller_ns, host_now_ns):
        estimate = self.estimate(host_now_ns)
        if estimate is None or abs(controller_ns - estimate.last_controller_ns) > self._max_age_ns:
            return None
        return estimate.mapping.to_host_ns(controller_ns)


class ClockMonitor:
    """Continuously refresh a LiveClock using a caller-owned session factory."""
    _RECONNECT_INITIAL_DELAY_S = 0.1
    _RECONNECT_MAX_DELAY_S = 2.0
    def __init__(self, session_factory, *, interval_s=.1, tracker=None, quality=None):
        if not 0.02 <= interval_s <= 1:
            raise ValueError('clock monitor interval must be in [0.02, 1] seconds')
        self.tracker = tracker if tracker is not None else LiveClock()
        self._session_factory = session_factory
        self._interval = interval_s
        self._stop = threading.Event()
        self._thread = None
        self.last_error = None
        self._quality = quality if quality is not None else ClockQuality()
        self._quality_lock = threading.Lock()

    def health(self):
        with self._quality_lock:
            return self._quality.check(time.monotonic_ns())

    def ready_estimate(self, host_now_ns, *, not_before_ns=0):
        with self._quality_lock:
            health = self._quality.check(host_now_ns)
            if self._stop.is_set() or health.state != ClockState.READY:
                return None
            estimate = self.tracker.estimate(host_now_ns, not_before_ns=not_before_ns)
            if estimate is None or not self._quality.accepts(estimate):
                return None
            return replace(estimate, generation=health.generation)

    def map_event(self, controller_ns, host_now_ns):
        estimate = self.ready_estimate(host_now_ns)
        return None if estimate is None else estimate.map_event(controller_ns)

    def start(self):
        if self._thread is not None:
            raise RuntimeError('clock monitor already started')
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name='controller-clock', daemon=True)
        self._thread.start()

    def _run(self):
        delay = self._RECONNECT_INITIAL_DELAY_S
        while not self._stop.is_set():
            session = None
            first = True
            failed = False
            try:
                session = self._session_factory()
                session.open()
                with self._quality_lock:
                    self._quality.connected()
                while not self._stop.is_set():
                    sample = session.exchange(timeout_s=20 if first else 2)
                    first = False
                    with self._quality_lock:
                        if self.tracker.add(sample):
                            self._quality.connected()
                        estimate = self.tracker.estimate(sample.host_receive_ns)
                        self._quality.observe(sample.host_receive_ns, sample.network_rtt_ns, estimate)
                    self.last_error = None
                    delay = self._RECONNECT_INITIAL_DELAY_S
                    if self._stop.wait(self._interval):
                        break
            except Exception as exc:
                self.last_error = str(exc)
                failed = True
            finally:
                with self._quality_lock:
                    self.tracker.clear()
                    self._quality.disconnected()
                if session is not None:
                    try:
                        session.close()
                    except Exception as exc:
                        self.last_error = str(exc)
                        failed = True
            if failed:
                if not self._stop.is_set():
                    if self._stop.wait(delay):
                        break
                    delay = min(delay * 2, self._RECONNECT_MAX_DELAY_S)

    def wait_ready(self, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.health().state == ClockState.READY:
                return True
            if self._thread is not None and not self._thread.is_alive():
                return False
            time.sleep(.05)
        return False

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=22)
            if self._thread.is_alive():
                raise RuntimeError('clock monitor did not stop')
            self._thread = None

"""Freshness-checked controller clock mappings for streaming observations."""
from collections import deque
from dataclasses import dataclass
import threading
import time

from .clock_alignment import fit_clock_map


@dataclass(frozen=True)
class ClockEstimate:
    mapping: object
    last_host_ns: int
    last_controller_ns: int
    minimum_rtt_ns: int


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
            if self._samples:
                last = self._samples[-1]
                if (sample.controller_receive_ns <= last.controller_receive_ns or
                    sample.host_send_ns <= last.host_send_ns or
                    sample.host_send_ns - last.host_receive_ns > self._max_age_ns):
                    self._samples.clear()
            self._samples.append(sample)

    def estimate(self, host_now_ns):
        with self._lock:
            samples = list(self._samples)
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
                             min(s.network_rtt_ns for s in samples))

    def map_event(self, controller_ns, host_now_ns):
        estimate = self.estimate(host_now_ns)
        if estimate is None or abs(controller_ns - estimate.last_controller_ns) > self._max_age_ns:
            return None
        return estimate.mapping.to_host_ns(controller_ns)


class ClockMonitor:
    """Continuously refresh a LiveClock using a caller-owned session factory."""
    def __init__(self, session_factory, *, interval_s=.1, tracker=None):
        if not 0.02 <= interval_s <= 1:
            raise ValueError('clock monitor interval must be in [0.02, 1] seconds')
        self.tracker = tracker if tracker is not None else LiveClock()
        self._session_factory = session_factory
        self._interval = interval_s
        self._stop = threading.Event()
        self._thread = None
        self.last_error = None

    def start(self):
        if self._thread is not None:
            raise RuntimeError('clock monitor already started')
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name='controller-clock', daemon=True)
        self._thread.start()

    def _run(self):
        session = None
        try:
            session = self._session_factory()
            session.open()
            first = True
            while not self._stop.is_set():
                sample = session.exchange(timeout_s=20 if first else 2)
                first = False
                self.tracker.add(sample)
                if self._stop.wait(self._interval):
                    break
        except Exception as exc:
            self.last_error = str(exc)
        finally:
            if session is not None:
                session.close()

    def wait_ready(self, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.tracker.estimate(time.monotonic_ns()) is not None:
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

"""Own camera pipelines and expose non-blocking color and depth snapshots."""
import logging
import threading
import time
from dataclasses import dataclass, replace

from robot_integration.camera.backends.process import ProcessRealSenseBackend
from robot_integration.camera.buffer import FrameBuffer
from robot_integration.camera.synchronizer import FrameSynchronizer
from robot_integration.information.camera import DepthFrameSet
from robot_integration.parameters.camera import Settings

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class CameraHealth:
    connected: bool
    frames: int
    errors: int
    last_error: str | None
    timeouts: int = 0
    stalled: bool = False
    depth_frames: int = 0
    # An opened pipeline is not ready until every enabled stream yields a frame.
    ready: bool = False


class CameraManager:
    _RECONNECT_INITIAL_DELAY_S = 0.1
    _RECONNECT_MAX_DELAY_S = 5.0
    _MAX_CONSECUTIVE_TIMEOUTS = 5
    _NO_PROGRESS_MIN_TIMEOUT_S = 0.1
    _FIRST_FRAME_GRACE_S = 3.0
    def __init__(self, settings: Settings, backend_factory=ProcessRealSenseBackend, *, on_accepted_frame=None):
        if settings.usb_recovery:
            raise ValueError("usb_recovery is unsupported for independent cameras; use camera.recovery.recover() manually")
        self.settings = settings
        self._on_accepted_frame = on_accepted_frame
        self.configs = {c.name: c for c in settings.cameras}
        self.buffers = {c.name: FrameBuffer(settings.buffer_size) for c in settings.cameras}
        self.depth_buffers = {c.name: FrameBuffer(settings.buffer_size) for c in settings.cameras if c.depth.enabled}
        self.backends = {c.name: backend_factory(c) for c in settings.cameras}
        self.sync = FrameSynchronizer(self.buffers, settings.reference, settings.max_age_ms, settings.max_skew_ms)
        self.depth_sync = (FrameSynchronizer(self.depth_buffers, settings.reference, settings.max_age_ms, settings.max_skew_ms)
                           if len(self.depth_buffers) == len(settings.cameras) else None)
        self._stop = threading.Event()
        self._threads = []
        self._lock = threading.Lock()
        self._health = {c.name: CameraHealth(False, 0, 0, None) for c in settings.cameras}
        self._last = {}
        self._epochs = {name: 0 for name in self.backends}
        self._boundaries = {}
        self._pending_streams = {}
        self._camera_generation = {}
        self._last_timeout_log = {}
        self._last_disconnect_log = {}
        self._close_errors = {}

    def start(self) -> None:
        if self._threads:
            raise RuntimeError("CameraManager already started")
        if self._close_errors:
            raise RuntimeError("camera resources remain in use; call stop() again before restarting")
        # USB recovery resets every enumerated RealSense device, so a worker
        # must not invoke it for one camera's failure and interrupt healthy peers.
        self._stop.clear()
        for name in self.backends:
            t = threading.Thread(target=self._camera_worker, args=(name,), name=f"camera-{name}", daemon=True)
            t.start()
            self._threads.append(t)

    def _camera_worker(self, name: str) -> None:
        backend = self.backends[name]
        delay = self._RECONNECT_INITIAL_DELAY_S
        while not self._stop.is_set():
            opened = False
            close_failed = False
            try:
                backend.open()
                opened = True
                with self._lock:
                    h = self._health[name]
                    self._health[name] = replace(h, connected=True, ready=False, stalled=False, last_error=None)
                logger.info("Camera %s connected", name)
                def on_frame():
                    nonlocal delay
                    delay = self._RECONNECT_INITIAL_DELAY_S
                self._capture(name, on_frame)
                if self._stop.is_set():
                    break
                error = "Camera capture stopped"
            except Exception as exc:
                if self._stop.is_set():
                    break
                error = str(exc)
                now = time.monotonic()
                if now - self._last_disconnect_log.get(name, float("-inf")) >= 10:
                    logger.warning("Camera %s disconnected: %s", name, exc)
                    self._last_disconnect_log[name] = now
            finally:
                try:
                    backend.close()
                except Exception as exc:
                    logger.exception("Error closing %s", name)
                    close_failed = True
                    with self._lock:
                        self._close_errors[name] = str(exc)
                if opened or not self._stop.is_set():
                    with self._lock:
                        self._invalidate_camera(name, 'disconnect')
                        for key in ((name, 'color'), (name, 'depth')):
                            self._last.pop(key, None)
                        h = self._health[name]
                        self._health[name] = replace(h, connected=False, ready=False, stalled=False,
                                                     errors=h.errors + int(not self._stop.is_set()),
                                                     last_error=error if not self._stop.is_set() else h.last_error)
            if close_failed:
                logger.error("Camera %s worker stopped: the previous process could not be released", name)
                return
            if not self._stop.is_set():
                if self._stop.wait(delay):
                    break
                delay = min(delay * 2, self._RECONNECT_MAX_DELAY_S)

    def _invalidate_camera(self, name, reason, stamp=0):
        # Caller holds _lock: clear both streams as one camera-local boundary.
        self._epochs[name] += 1
        self.buffers[name].clear()
        if name in self.depth_buffers:
            self.depth_buffers[name].clear()
        self._boundaries[name] = (stamp, reason)
        cfg = self.configs[name]
        self._pending_streams[name] = ({'color'} if cfg.enable_color else set()) | (
            {'depth'} if cfg.depth.enabled else set())

    def data_discontinuities(self, *, rgbd=False):
        with self._lock:
            return tuple(f'camera.{name}:awaiting_{stream}_after_{self._boundaries[name][1]}'
                         for name, streams in self._pending_streams.items() for stream in sorted(streams)
                         if rgbd or stream == 'color')

    def _store(self, name, stream, frame, buffer):
        if frame is None:
            return False
        key = (name, stream)
        with self._lock:
            previous = self._last.get(key)
            stamp = frame.received_monotonic_ns
            generation = self._camera_generation.get(name, frame.generation)
            boundary = self._boundaries.get(name)
            if frame.generation < generation or (boundary and stamp < boundary[0]):
                return False
            reconnect = frame.generation > generation
            if previous is not None and not reconnect and frame.generation == previous.generation:
                if stamp < previous.received_monotonic_ns:
                    return False
                if (frame.number, frame.device_timestamp_ms, frame.timestamp_domain) == (
                        previous.number, previous.device_timestamp_ms, previous.timestamp_domain):
                    return False
                domain_changed = frame.timestamp_domain != previous.timestamp_domain
                counter_back = frame.number < previous.number
                clock_back = frame.device_timestamp_ms < previous.device_timestamp_ms
                # A lone backwards counter (except explicit zero) with forward
                # time is ambiguous; don't move the baseline on such reads.
                cfg = self.configs[name]
                fps = cfg.fps if stream == 'color' else cfg.depth.fps
                # Nearby reordered samples with consistent backwards movement
                # are discarded; zero and domain changes remain explicit boundaries.
                nearby_reorder = (not domain_changed and clock_back and 0 < frame.number < previous.number
                                  and previous.number - frame.number <= 2
                                  and previous.device_timestamp_ms - frame.device_timestamp_ms <= 2000 / fps)
                if nearby_reorder:
                    return False
                reset = domain_changed or clock_back or (counter_back and frame.number == 0)
                if not reset and frame.number <= previous.number:
                    return False
                if reset and stream not in self._pending_streams.get(name, ()):
                    self._invalidate_camera(name, f'{stream}_reset', stamp)
                    logger.warning("Camera %s %s data epoch reset", name, stream)
            if reconnect:
                self._invalidate_camera(name, 'reconnect', stamp)
            self._camera_generation[name] = frame.generation
            frame = replace(frame, data_epoch=self._epochs[name])
            self._last[key] = frame
            buffer.push(frame)
            if name in self._pending_streams:
                self._pending_streams[name].discard(stream)
        # Diagnostic observer: workers may call concurrently. No image I/O,
        # and never hold the manager lock while running external code.
        if self._on_accepted_frame is not None:
            self._on_accepted_frame(name, stream, frame)
        return True

    def _capture(self, name: str, on_frame=None) -> None:
        backend = self.backends[name]
        consecutive_timeouts = 0
        config = self.configs[name]
        stream_fps = {}
        if config.enable_color:
            stream_fps["color"] = config.fps
        if config.depth.enabled:
            stream_fps["depth"] = config.depth.fps
        last_progress = {stream: time.monotonic() for stream in stream_fps}
        received_streams = set()
        read_timeout_s = self.settings.read_timeout_ms / 1000
        # Give every enabled stream several of its own frame periods, even
        # when the SDK read timeout is shorter than a single frame period.
        no_progress_timeout = {
            stream: max(read_timeout_s * self._MAX_CONSECUTIVE_TIMEOUTS,
                        self._MAX_CONSECUTIVE_TIMEOUTS / fps,
                        self._NO_PROGRESS_MIN_TIMEOUT_S)
            for stream, fps in stream_fps.items()
        }
        def progress_deadline(stream):
            return (no_progress_timeout[stream] if stream in received_streams else
                    max(no_progress_timeout[stream], self._FIRST_FRAME_GRACE_S))
        while not self._stop.is_set():
            try:
                # All backends return the same sample type, including RGB-only capture.
                samples = backend.read_samples(timeout_s=read_timeout_s)
                color_new = self._store(name, "color", samples.color, self.buffers[name])
                depth_new = (self._store(name, "depth", samples.depth, self.depth_buffers[name])
                             if name in self.depth_buffers else False)
                now = time.monotonic()
                if color_new:
                    last_progress["color"] = now
                    received_streams.add("color")
                if depth_new:
                    last_progress["depth"] = now
                    received_streams.add("depth")
                stalled_streams = [stream for stream, progress in last_progress.items()
                                   if now - progress >= progress_deadline(stream)]
                if stalled_streams:
                    streams = ", ".join(stalled_streams)
                    raise RuntimeError(f"Camera {name}: no new {streams} frame within its progress deadline")
                if color_new or depth_new:
                    consecutive_timeouts = 0
                    if on_frame is not None:
                        on_frame()
                    with self._lock:
                        h = self._health[name]
                        self._health[name] = replace(h, frames=h.frames + int(color_new),
                                                     depth_frames=h.depth_frames + int(depth_new),
                                                     ready=received_streams == set(last_progress),
                                                     last_error=None, stalled=False)
            except TimeoutError as exc:
                if self._stop.is_set():
                    break
                now = time.monotonic()
                consecutive_timeouts += 1
                stalled = (consecutive_timeouts >= 2 and any(
                    now - progress >= max(read_timeout_s * 2, 2 / stream_fps[stream])
                    for stream, progress in last_progress.items()
                ))
                with self._lock:
                    h = self._health[name]
                    self._health[name] = replace(h, ready=False if stalled else h.ready,
                                                 last_error=str(exc) if stalled else h.last_error,
                                                 timeouts=h.timeouts + 1, stalled=stalled)
                if stalled:
                    received_streams.clear()
                if (consecutive_timeouts >= self._MAX_CONSECUTIVE_TIMEOUTS and any(
                        now - progress >= progress_deadline(stream)
                        for stream, progress in last_progress.items())):
                    raise RuntimeError(f"Camera {name}: {consecutive_timeouts} consecutive frame timeouts") from exc
                if stalled and now - self._last_timeout_log.get(name, float("-inf")) >= 10:
                    logger.warning("Camera %s timed out waiting for a frame; continuing: %s", name, exc)
                    self._last_timeout_log[name] = now
            except Exception as exc:
                if self._stop.is_set():
                    break
                raise exc

    def latest_frame(self, name):
        return self.buffers[name].latest()

    def latest_frameset(self, *, strategy='nearest'):
        with self._lock:
            if not all(h.connected for h in self._health.values()):
                return None
            ref = self.buffers[self.settings.reference].latest()
            return None if ref is None else self.sync.match(ref, strategy=strategy)

    def latest_depth_frame(self, name):
        if name not in self.backends:
            raise KeyError(name)
        buffer = self.depth_buffers.get(name)
        return None if buffer is None else buffer.latest()

    def latest_depth_frameset(self):
        if self.depth_sync is None:
            return None
        with self._lock:
            if not all(h.connected for h in self._health.values()):
                return None
            ref = self.depth_buffers[self.settings.reference].latest()
            result = None if ref is None else self.depth_sync.match(ref)
        return None if result is None else DepthFrameSet(result.reference, result.frames, result.skew_ns, result.time_basis)

    def get_health(self):
        with self._lock:
            return dict(self._health)

    def wait_until_ready(self, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if (self.latest_frameset() is not None or
                    (all(not c.enable_color for c in self.settings.cameras) and self.latest_depth_frameset() is not None)):
                return True
            if self._stop.wait(0.01):
                break
        return False

    def stop(self) -> None:
        self._stop.set()
        for thread in self._threads:
            # Child startup and shutdown are bounded separately from reads.
            thread.join(timeout=max(self.settings.read_timeout_ms / 1000 + 2.0, 10.0))
            if thread.is_alive():
                logger.error("Capture thread %s did not stop; manager cannot be restarted yet", thread.name)
        self._threads = [thread for thread in self._threads if thread.is_alive()]
        if self._threads:
            raise RuntimeError("camera capture thread did not stop; resources remain in use")
        # A child stuck in an uninterruptible kernel call can survive kill.
        # Keep its resources and report failure instead of silently restarting.
        for name in tuple(self._close_errors):
            try:
                self.backends[name].close()
            except Exception as exc:
                self._close_errors[name] = str(exc)
            else:
                del self._close_errors[name]
        if self._close_errors:
            raise RuntimeError(f"camera resources remain in use: {self._close_errors}")
        with self._lock:
            for name in self.backends:
                self._invalidate_camera(name, 'stop')
            self._health = {name: replace(h, connected=False, ready=False, stalled=False) for name, h in self._health.items()}
            self._last.clear()
            self._camera_generation.clear()
        self._last_timeout_log.clear()
        self._last_disconnect_log.clear()

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.stop()

    def close(self) -> None:
        """Alias of stop() so components share one connect/close contract."""
        self.stop()

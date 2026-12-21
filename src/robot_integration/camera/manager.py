"""Own camera pipelines and expose non-blocking color and depth snapshots."""
import logging
import threading
import time
from dataclasses import dataclass, replace

from robot_integration.camera.backends.realsense import CameraWedgeError, RealSenseBackend
from robot_integration.camera.buffer import FrameBuffer
from robot_integration.camera.recovery import recover
from robot_integration.camera.synchronizer import FrameSynchronizer
from robot_integration.information.camera import CameraSamples, DepthFrameSet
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


class CameraManager:
    def __init__(self, settings: Settings, backend_factory=RealSenseBackend):
        self.settings = settings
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
        self._last_timeout_log = {}

    def start(self) -> None:
        if self._threads:
            raise RuntimeError("CameraManager already started")
        self._stop.clear()
        try:
            self._open_backends()
        except CameraWedgeError:
            if not self.settings.usb_recovery:
                self.stop()
                raise
            logger.warning("Camera open hit a UVC EIO wedge; recovering USB devices once")
            self.stop()
            recover(c.serial for c in self.settings.cameras)
            self._stop.clear()  # stop() above set the event; capture threads have not started yet
            try:
                self._open_backends()
            except BaseException:
                self.stop()
                raise
        except BaseException:
            self.stop()
            raise
        try:
            self._start_capture_threads()
        except BaseException:
            self.stop()
            raise

    def _open_backends(self) -> None:
        for name, backend in self.backends.items():
            backend.open()
            with self._lock:
                self._health[name] = CameraHealth(True, 0, 0, None)
            logger.info("Camera %s connected", name)

    def _start_capture_threads(self) -> None:
        for name in self.backends:
            t = threading.Thread(target=self._capture, args=(name,), name=f"camera-{name}", daemon=True)
            t.start()
            self._threads.append(t)

    def _store(self, name, stream, frame, buffer):
        if frame is None:
            return False
        key = (name, stream)
        previous = self._last.get(key)
        identity = (frame.generation, frame.number, frame.device_timestamp_ms, frame.timestamp_domain)
        if previous and identity == previous:
            return False
        if previous and (identity[0] != previous[0] or identity[1] < previous[1] or identity[2] < previous[2] or identity[3] != previous[3]):
            buffer.clear()
            logger.warning("Camera %s %s frame clock or sequence reset", name, stream)
        self._last[key] = identity
        buffer.push(frame)
        return True

    def _capture(self, name: str) -> None:
        backend = self.backends[name]
        while not self._stop.is_set():
            try:
                if name in self.depth_buffers:
                    samples = backend.read_samples(timeout_s=self.settings.read_timeout_ms / 1000)
                else:
                    samples = CameraSamples(color=backend.read(timeout_s=self.settings.read_timeout_ms / 1000))
                color_new = self._store(name, "color", samples.color, self.buffers[name])
                depth_new = (self._store(name, "depth", samples.depth, self.depth_buffers[name])
                             if name in self.depth_buffers else False)
                if color_new or depth_new:
                    with self._lock:
                        h = self._health[name]
                        self._health[name] = replace(h, frames=h.frames + int(color_new),
                                                     depth_frames=h.depth_frames + int(depth_new),
                                                     last_error=None, stalled=False)
            except TimeoutError as exc:
                if self._stop.is_set():
                    break
                with self._lock:
                    h = self._health[name]
                    self._health[name] = replace(h, last_error=str(exc), timeouts=h.timeouts + 1, stalled=True)
                now = time.monotonic()
                if now - self._last_timeout_log.get(name, float("-inf")) >= 10:
                    logger.warning("Camera %s timed out waiting for a frame; continuing: %s", name, exc)
                    self._last_timeout_log[name] = now
            except Exception as exc:
                if self._stop.is_set():
                    break
                logger.warning("Camera %s stopped after read failure: %s", name, exc)
                self.buffers[name].clear()
                if name in self.depth_buffers:
                    self.depth_buffers[name].clear()
                with self._lock:
                    h = self._health[name]
                    self._health[name] = replace(h, connected=False, errors=h.errors + 1, last_error=str(exc), stalled=False)
                break

    def latest_frame(self, name):
        return self.buffers[name].latest()

    def latest_frameset(self):
        with self._lock:
            if not all(h.connected for h in self._health.values()):
                return None
        ref = self.buffers[self.settings.reference].latest()
        return None if ref is None else self.sync.match(ref)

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
            thread.join(timeout=self.settings.read_timeout_ms / 1000 + 1.0)
            if thread.is_alive():
                logger.error("Capture thread %s did not stop", thread.name)
        self._threads.clear()
        for name, backend in self.backends.items():
            try:
                backend.close()
            except Exception:
                logger.exception("Error closing %s", name)
            self.buffers[name].clear()
            if name in self.depth_buffers:
                self.depth_buffers[name].clear()
        with self._lock:
            self._health = {name: replace(h, connected=False, stalled=False) for name, h in self._health.items()}
        self._last.clear()
        self._last_timeout_log.clear()

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.stop()

    def close(self) -> None:
        """Alias of stop() so components share one connect/close contract."""
        self.stop()

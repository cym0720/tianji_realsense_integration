import time
from types import MappingProxyType
from robot_integration.information.camera import Frame, FrameSet
from robot_integration.camera.buffer import FrameBuffer


class FrameSynchronizer:
    """Approximate matching by host receive monotonic time, not exposure time."""
    def __init__(self, buffers: dict[str, FrameBuffer], reference: str, max_age_ms: float, max_skew_ms: float):
        self.buffers, self.reference = buffers, reference
        self.max_age_ns = int(max_age_ms * 1e6)
        self.max_skew_ns = int(max_skew_ms * 1e6)

    def match(self, reference: Frame, now_ns: int | None = None) -> FrameSet | None:
        now = time.monotonic_ns() if now_ns is None else now_ns
        if reference.camera != self.reference or not 0 <= now - reference.received_monotonic_ns <= self.max_age_ns:
            return None
        frames = {self.reference: reference}
        for name, buffer in self.buffers.items():
            if name == self.reference:
                continue
            candidates = buffer.snapshot()
            if not candidates:
                return None
            newest_generation = max(f.generation for f in candidates)
            eligible = (f for f in candidates if f.camera == name and f.generation == newest_generation
                        and 0 <= now - f.received_monotonic_ns <= self.max_age_ns
                        and abs(f.received_monotonic_ns - reference.received_monotonic_ns) <= self.max_skew_ns)
            frame = min(eligible, key=lambda f: abs(f.received_monotonic_ns - reference.received_monotonic_ns),
                        default=None)
            if frame is None:
                return None
            frames[name] = frame
        skews = {name: f.received_monotonic_ns - reference.received_monotonic_ns for name, f in frames.items()}
        return FrameSet(self.reference, MappingProxyType(frames), MappingProxyType(skews))
import time
from types import MappingProxyType
from robot_integration.information.camera import FrameSet
from robot_integration.camera.buffer import FrameBuffer


def select_frame(candidates, name, target_ns, now_ns, max_age_ns, max_skew_ns, *,
                 strategy='nearest', generation=None):
    """Filter by stream identity, active generation and time before ranking."""
    if strategy not in ('nearest', 'causal'):
        raise ValueError('strategy must be nearest or causal')
    frames = tuple(frame for frame in candidates if frame.camera == name)
    newest = max((frame.generation for frame in frames), default=None)
    if generation is not None and newest != generation:
        return None
    eligible = (f for f in frames if f.generation == newest
                and 0 <= now_ns - f.received_monotonic_ns <= max_age_ns
                and abs(f.received_monotonic_ns - target_ns) <= max_skew_ns
                and (strategy != 'causal' or f.received_monotonic_ns <= target_ns))
    return min(eligible, key=lambda f: (abs(f.received_monotonic_ns - target_ns),
                                        f.received_monotonic_ns > target_ns), default=None)


class FrameSynchronizer:
    """Approximate matching by host receive monotonic time, not exposure time."""
    def __init__(self, buffers: dict[str, FrameBuffer], reference: str, max_age_ms: float, max_skew_ms: float):
        self.buffers, self.reference = buffers, reference
        self.max_age_ns = int(max_age_ms * 1e6)
        self.max_skew_ns = int(max_skew_ms * 1e6)

    def match(self, reference, now_ns: int | None = None, *, strategy='nearest') -> FrameSet | None:
        now = time.monotonic_ns() if now_ns is None else now_ns
        if reference.camera != self.reference or not 0 <= now - reference.received_monotonic_ns <= self.max_age_ns:
            return None
        frames = {self.reference: reference}
        for name, buffer in self.buffers.items():
            if name == self.reference:
                continue
            frame = select_frame(buffer.snapshot(), name, reference.received_monotonic_ns,
                                 now, self.max_age_ns, self.max_skew_ns, strategy=strategy)
            if frame is None:
                return None
            frames[name] = frame
        skews = {name: f.received_monotonic_ns - reference.received_monotonic_ns for name, f in frames.items()}
        return FrameSet(self.reference, MappingProxyType(frames), MappingProxyType(skews))
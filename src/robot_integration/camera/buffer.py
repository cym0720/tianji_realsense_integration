from collections import deque
from threading import Lock
from robot_integration.information.camera import DepthFrame, Frame


class FrameBuffer:
    def __init__(self, capacity: int):
        if capacity < 1:
            raise ValueError("capacity must be positive")
        self._frames = deque(maxlen=capacity)
        self._lock = Lock()
        self.overwritten = 0

    def push(self, frame: Frame | DepthFrame) -> None:
        with self._lock:
            if len(self._frames) == self._frames.maxlen:
                self.overwritten += 1
            self._frames.append(frame)

    def snapshot(self) -> tuple[Frame | DepthFrame, ...]:
        with self._lock:
            return tuple(self._frames)

    def latest(self) -> Frame | DepthFrame | None:
        frames = self.snapshot()
        return frames[-1] if frames else None

    def clear(self) -> None:
        with self._lock:
            self._frames.clear()

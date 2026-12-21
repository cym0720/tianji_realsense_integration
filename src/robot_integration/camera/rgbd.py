"""Non-blocking RGB-D snapshots from the manager's shared stream buffers."""
import time
from types import MappingProxyType

from robot_integration.information.camera import RGBDFrame, RGBDFrameSet


class RGBDCameraAPI:
    """Independently cache color and depth and match both against reference color.

    The caller owns one CameraManager. All cameras need both streams enabled for
    a complete set. Optional depth-to-color alignment is declared by each
    depth frame. Matching uses host receive times, not exposure times.
    """

    def __init__(self, manager):
        self._manager = manager

    def latest_frameset(self, *, now_ns=None):
        manager = self._manager
        cameras = manager.settings.cameras
        if not all(c.enable_color and c.depth.enabled for c in cameras):
            return None
        if not all(h.connected for h in manager.get_health().values()):
            return None
        reference_name = manager.settings.reference
        reference = manager.buffers[reference_name].latest()
        if reference is None:
            return None
        now = time.monotonic_ns() if now_ns is None else now_ns
        target = reference.received_monotonic_ns
        max_age = int(manager.settings.max_age_ms * 1e6)
        max_skew = int(manager.settings.max_skew_ms * 1e6)

        def closest(buffer):
            candidates = buffer.snapshot()
            if not candidates:
                return None
            chosen = min(candidates, key=lambda frame: abs(frame.received_monotonic_ns - target))
            age = now - chosen.received_monotonic_ns
            if not 0 <= age <= max_age or abs(chosen.received_monotonic_ns - target) > max_skew:
                return None
            return chosen

        frames, color_skew, depth_skew = {}, {}, {}
        for camera in cameras:
            color = reference if camera.name == reference_name else closest(manager.buffers[camera.name])
            depth = closest(manager.depth_buffers[camera.name])
            if color is None or depth is None or not 0 <= now - color.received_monotonic_ns <= max_age:
                return None
            frames[camera.name] = RGBDFrame(color, depth)
            color_skew[camera.name] = color.received_monotonic_ns - target
            depth_skew[camera.name] = depth.received_monotonic_ns - target
        return RGBDFrameSet(reference_name, target, MappingProxyType(frames),
                            MappingProxyType(color_skew), MappingProxyType(depth_skew))

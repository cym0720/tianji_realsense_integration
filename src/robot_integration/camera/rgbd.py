"""Non-blocking RGB-D snapshots from the manager's shared stream buffers."""
import time
from types import MappingProxyType

from robot_integration.information.camera import RGBDFrame, RGBDFrameSet
from .synchronizer import select_frame


class RGBDCameraAPI:
    """Independently cache color and depth and match both against reference color.

    The caller owns one CameraManager. All cameras need both streams enabled for
    a complete set. Optional depth-to-color alignment is declared by each
    depth frame. Matching uses host receive times, not exposure times.
    """

    def __init__(self, manager):
        self._manager = manager

    def data_discontinuities(self):
        return self._manager.data_discontinuities(rgbd=True)

    def latest_frameset(self, *, now_ns=None, strategy='nearest'):
        manager = self._manager
        with manager._lock:
            return self._match(now_ns, strategy)

    def _match(self, now_ns, strategy):
        manager = self._manager
        cameras = manager.settings.cameras
        if not all(c.enable_color and c.depth.enabled for c in cameras):
            return None
        if not all(h.connected for h in manager._health.values()):
            return None
        reference_name = manager.settings.reference
        reference = manager.buffers[reference_name].latest()
        if reference is None:
            return None
        now = time.monotonic_ns() if now_ns is None else now_ns
        target = reference.received_monotonic_ns
        max_age = int(manager.settings.max_age_ms * 1e6)
        max_skew = int(manager.settings.max_skew_ms * 1e6)

        frames, color_skew, depth_skew = {}, {}, {}
        for camera in cameras:
            name = camera.name
            color_buffer = manager.buffers[name].snapshot()
            depth_buffer = manager.depth_buffers[name].snapshot()
            generation = max((f.generation for f in (*color_buffer, *depth_buffer) if f.camera == name),
                             default=None)
            if name == reference_name:
                if generation != reference.generation or not 0 <= now - target <= max_age:
                    return None
                color = reference
            else:
                color = select_frame(color_buffer, name, target, now, max_age, max_skew,
                                     strategy=strategy, generation=generation)
            depth = select_frame(depth_buffer, name, target, now, max_age, max_skew,
                                 strategy=strategy, generation=generation)
            if color is None or depth is None or color.data_epoch != depth.data_epoch:
                return None
            frames[camera.name] = RGBDFrame(color, depth)
            color_skew[camera.name] = color.received_monotonic_ns - target
            depth_skew[camera.name] = depth.received_monotonic_ns - target
        return RGBDFrameSet(reference_name, target, MappingProxyType(frames),
                            MappingProxyType(color_skew), MappingProxyType(depth_skew))

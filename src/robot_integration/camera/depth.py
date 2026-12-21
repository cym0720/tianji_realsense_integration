"""Depth-only consumer facade over the shared camera manager."""
from robot_integration.camera.manager import CameraManager
from robot_integration.information.camera import DepthFrame, DepthFrameSet


class DepthCameraAPI:
    """Read native depth through a shared manager; this facade does not own it.

    Start and stop the manager once. Use the same manager for color and depth;
    starting an additional manager for the same serials would contend for devices.
    """

    def __init__(self, manager: CameraManager):
        self._manager = manager

    def latest_frame(self, camera_name: str) -> DepthFrame | None:
        return self._manager.latest_depth_frame(camera_name)

    def latest_frameset(self) -> DepthFrameSet | None:
        return self._manager.latest_depth_frameset()

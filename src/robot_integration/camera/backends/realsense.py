"""One SDK pipeline per physical camera, optionally carrying color and depth."""
import time

import numpy as np

from robot_integration.camera.acquisition import configure_free_run
from robot_integration.information.camera import CameraSamples, DepthFrame, Frame
from robot_integration.parameters.camera import CameraConfig


class CameraWedgeError(RuntimeError):
    """A UVC EIO occurred; recovery may require intervention outside the SDK."""


class RealSenseBackend:
    def __init__(self, config: CameraConfig):
        self.config = config
        self._pipeline = None
        self._generation = 0
        self._depth_scale_m = None
        self.active_profiles = {}
        self.active_fps = None
        self.active_depth_fps = None
        self._align = None

    def open(self) -> None:
        import pyrealsense2 as rs

        context = rs.context()
        devices = [d for d in context.query_devices() if d.get_info(rs.camera_info.serial_number) == self.config.serial]
        if len(devices) != 1:
            raise RuntimeError(f"Camera {self.config.name}: serial {self.config.serial!r} not found")
        if self.config.depth.align_to_color and (not self.config.enable_color or not self.config.depth.enabled):
            raise ValueError("align_to_color requires both color and depth streams")
        if not self.config.enable_color and not self.config.depth.enabled:
            raise ValueError("At least one camera stream must be enabled")
        if self.config.configure_free_run:
            configure_free_run(devices[0], rs)
        cfg = rs.config()
        cfg.enable_device(self.config.serial)
        if self.config.enable_color:
            cfg.enable_stream(rs.stream.color, self.config.width, self.config.height, rs.format.rgb8, self.config.fps)
        if self.config.depth.enabled:
            depth = self.config.depth
            cfg.enable_stream(rs.stream.depth, depth.width, depth.height, rs.format.z16, depth.fps)
        pipeline = rs.pipeline(context)
        try:
            profile = pipeline.start(cfg)
        except RuntimeError as exc:
            message = (
                f"Camera {self.config.name}: failed to start requested color/depth streams; "
                f"check supported profiles, USB bandwidth and device access: {exc}"
            )
            if "errno=5" in str(exc):
                # EIO may persist after re-enumeration; retain the original error.
                raise CameraWedgeError(message) from exc
            raise RuntimeError(message) from exc
        try:
            active = {}
            for name, enabled in (('color', self.config.enable_color), ('depth', self.config.depth.enabled)):
                if enabled:
                    spec = profile.get_stream(getattr(rs.stream, name)).as_video_stream_profile()
                    intr = spec.get_intrinsics()
                    active[name] = dict(width=spec.width(), height=spec.height(), fps=spec.fps(),
                        format=str(spec.format()), intrinsics=dict(fx=intr.fx, fy=intr.fy, cx=intr.ppx,
                        cy=intr.ppy, model=str(intr.model), coefficients=list(intr.coeffs)))
            if self.config.enable_color:
                self.active_fps = profile.get_stream(rs.stream.color).fps()
                if self.active_fps != self.config.fps:
                    raise RuntimeError(f"Camera {self.config.name}: requested {self.config.fps} FPS, but SDK selected {self.active_fps} FPS")
            if self.config.depth.enabled:
                self.active_depth_fps = profile.get_stream(rs.stream.depth).fps()
                if self.active_depth_fps != self.config.depth.fps:
                    raise RuntimeError(f"Camera {self.config.name}: requested depth {self.config.depth.fps} FPS, but SDK selected {self.active_depth_fps} FPS")
                self._depth_scale_m = float(profile.get_device().first_depth_sensor().get_depth_scale())
                if self.config.depth.align_to_color:
                    self._align = rs.align(rs.stream.color)
                if not np.isfinite(self._depth_scale_m) or self._depth_scale_m <= 0:
                    raise RuntimeError(f"Camera {self.config.name}: invalid depth scale {self._depth_scale_m}")
        except Exception:
            pipeline.stop()
            self.active_fps = self.active_depth_fps = self._depth_scale_m = self._align = None
            raise
        self.active_profiles = active
        self._pipeline = pipeline
        self._generation += 1

    def read_samples(self, timeout_s: float = 0.5) -> CameraSamples:
        if self._pipeline is None:
            raise RuntimeError("Camera is not open")
        ok, frames = self._pipeline.try_wait_for_frames(max(1, int(timeout_s * 1000)))
        if not ok:
            raise TimeoutError(f"No frame within {timeout_s:g}s")
        received = time.monotonic_ns()
        if self._align is not None:
            frames = self._align.process(frames)
        color = frames.get_color_frame() if self.config.enable_color else None
        depth = frames.get_depth_frame() if self.config.depth.enabled else None
        color_result = None
        depth_result = None
        if color:
            image = np.asanyarray(color.get_data()).copy(order="C")
            image.setflags(write=False)
            color_result = Frame(self.config.name, image, color.get_frame_number(), float(color.get_timestamp()),
                                 str(color.get_frame_timestamp_domain()), received, self._generation)
        if depth:
            image = np.asanyarray(depth.get_data()).copy(order="C")
            image.setflags(write=False)
            depth_result = DepthFrame(self.config.name, image, depth.get_frame_number(), float(depth.get_timestamp()),
                                      str(depth.get_frame_timestamp_domain()), received, self._generation,
                                      self._depth_scale_m, aligned_to="color" if self._align is not None else None)
        return CameraSamples(color=color_result, depth=depth_result)

    def close(self) -> None:
        pipeline, self._pipeline = self._pipeline, None
        self.active_profiles = {}
        self.active_fps = self.active_depth_fps = self._depth_scale_m = self._align = None
        if pipeline is not None:
            pipeline.stop()


def list_devices() -> list[dict[str, str]]:
    import pyrealsense2 as rs
    result = []
    for dev in rs.context().query_devices():
        info = {}
        for name, key in (("name", rs.camera_info.name), ("serial", rs.camera_info.serial_number),
                          ("firmware", rs.camera_info.firmware_version), ("usb_type", rs.camera_info.usb_type_descriptor)):
            if dev.supports(key):
                info[name] = dev.get_info(key)
        result.append(info)
    return result

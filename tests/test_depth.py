from dataclasses import replace
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from robot_integration.camera.depth import DepthCameraAPI
from robot_integration.camera.manager import CameraManager
from robot_integration.camera.rgbd import RGBDCameraAPI
from robot_integration.information.camera import CameraSamples, DepthFrame, Frame
from robot_integration.parameters.camera import CameraConfig, DepthConfig, Settings, load_settings


def depth(name, timestamp, number=1, scale=0.0001):
    image = np.array([[0, 1000]], dtype=np.uint16)
    image.setflags(write=False)
    return DepthFrame(name, image, number, 10.0, "hardware_clock", timestamp, 1, scale)


def color(name, timestamp, number=1):
    return Frame(name, np.zeros((1, 2, 3), np.uint8), number, 10.0, "hardware_clock", timestamp, 1)


def test_depth_unit_conversion_preserves_zero_and_input():
    d = depth("a", 10, scale=0.0001)
    meters = d.to_meters()
    assert meters.dtype == np.float32
    np.testing.assert_allclose(meters, [[0, 0.1]])
    assert d.image.dtype == np.uint16 and not d.image.flags.writeable
    meters[0, 1] = 42
    assert d.image[0, 1] == 1000


def test_config_depth_profiles(tmp_path):
    path = tmp_path / "config.yaml"
    config = {"devices": [{"name": "a", "serial": "serial"}], "default_profile": "test",
              "profiles": {"test": {"defaults": {"width": 424, "height": 240, "fps": 15}}},
              "sync": {"reference": "a"}}
    path.write_text(yaml.safe_dump(config))
    assert not load_settings(path).cameras[0].depth.enabled
    config["profiles"]["test"]["defaults"].update(enable_color=False, depth={"enabled": True, "width": 480, "height": 270, "fps": 15})
    path.write_text(yaml.safe_dump(config))
    camera = load_settings(path).cameras[0]
    assert not camera.enable_color and camera.depth.enabled and camera.depth.width == 480
    config["profiles"]["test"]["defaults"]["depth"]["enabled"] = False
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match="enable color, depth"):
        load_settings(path)


def test_depth_and_rgbd_sets_match_and_reject_stale_missing_streams():
    configs = tuple(CameraConfig(n, n, 2, 1, 30, depth=DepthConfig(True, 2, 1, 30)) for n in ("a", "b", "c"))
    manager = CameraManager(Settings(configs, "a", max_age_ms=100, max_skew_ms=20))
    from robot_integration.camera.manager import CameraHealth
    manager._health = {n: CameraHealth(True, 0, 0, None) for n in ("a", "b", "c")}
    t = 1_000_000_000
    for name, dt in (("a", 0), ("b", 3_000_000), ("c", -5_000_000)):
        manager.buffers[name].push(color(name, t + dt))
        manager.depth_buffers[name].push(depth(name, t + dt + 2_000_000))
    # Match against a controlled monotonic clock for deterministic age checks.
    assert manager.depth_sync.match(manager.depth_buffers["a"].latest(), now_ns=t + 10_000_000)
    rgbd = RGBDCameraAPI(manager).latest_frameset(now_ns=t + 10_000_000)
    assert set(rgbd.frames) == {"a", "b", "c"}
    assert rgbd.color_skew_ns["b"] == 3_000_000
    assert rgbd.depth_skew_ns["c"] == -3_000_000
    assert rgbd.frames["a"].depth.format == "z16"
    assert RGBDCameraAPI(manager).latest_frameset(now_ns=t + 200_000_000) is None
    manager.depth_buffers["b"].clear()
    assert RGBDCameraAPI(manager).latest_frameset(now_ns=t + 10_000_000) is None


def test_rgbd_filters_before_ranking_and_does_not_mix_camera_generations():
    from robot_integration.camera.manager import CameraHealth
    configs = tuple(CameraConfig(n, n, 2, 1, 30, depth=DepthConfig(True, 2, 1, 30)) for n in ('a', 'b'))
    manager = CameraManager(Settings(configs, 'a', max_age_ms=100, max_skew_ms=20))
    manager._health = {n: CameraHealth(True, 0, 0, None) for n in ('a', 'b')}
    t, ms = 1_000_000_000, 1_000_000
    manager.buffers['a'].push(color('a', t))
    manager.depth_buffers['a'].push(depth('a', t))
    manager.buffers['b'].push(color('b', t-5*ms))
    manager.depth_buffers['b'].push(depth('b', t-6*ms))
    manager.buffers['b'].push(color('b', t+2*ms, number=2))
    manager.depth_buffers['b'].push(depth('b', t+2*ms, number=2))
    api = RGBDCameraAPI(manager)

    result = api.latest_frameset(now_ns=t+ms)
    assert result is not None and result.frames['b'].depth.number == 1
    result = api.latest_frameset(now_ns=t+3*ms)
    assert result is not None and result.frames['b'].color.number == 2
    result = api.latest_frameset(now_ns=t+3*ms, strategy='causal')
    assert result is not None and result.frames['b'].color.number == 1
    rgb = manager.sync.match(manager.buffers['a'].latest(), t+3*ms, strategy='causal')
    assert rgb is not None and rgb.frames['b'].number == 1

    manager.buffers['b'].push(replace(color('b', t-4*ms), generation=2))
    assert api.latest_frameset(now_ns=t+3*ms, strategy='causal') is None
    manager.depth_buffers['b'].push(replace(depth('b', t-3*ms), generation=2))
    result = api.latest_frameset(now_ns=t+3*ms, strategy='causal')
    assert result is not None and result.frames['a'].color.generation == 1
    assert result.frames['b'].color.generation == result.frames['b'].depth.generation == 2


def test_depth_only_manager_separate_api_and_repeated_frames():
    class Fake:
        def __init__(self, cfg): self.cfg, self.n = cfg, 0
        def open(self): pass
        def close(self): pass
        def read_samples(self, timeout_s):
            time.sleep(.005)
            self.n += 1
            return CameraSamples(depth=depth(self.cfg.name, time.monotonic_ns(), self.n))
    cfg = tuple(CameraConfig(n, n, 2, 1, 30, enable_color=False,
                             depth=DepthConfig(True, 2, 1, 15)) for n in ("a", "b", "c"))
    manager = CameraManager(Settings(cfg, "a", max_age_ms=500, max_skew_ms=100), Fake)
    api = DepthCameraAPI(manager)
    manager.start()
    try:
        assert manager.wait_until_ready(1)
        assert manager.latest_frameset() is None
        assert api.latest_frame("b").image.dtype == np.uint16
        assert set(api.latest_frameset().frames) == {"a", "b", "c"}
        assert all(h.depth_frames > 0 and h.frames == 0 for h in manager.get_health().values())
        assert RGBDCameraAPI(manager).latest_frameset() is None
        with pytest.raises(KeyError): api.latest_frame("unknown")
    finally:
        manager.stop()
    assert api.latest_frameset() is None


def test_store_duplicate_depth_does_not_refresh_timestamp():
    cfg = CameraConfig("a", "a", 2, 1, 30, depth=DepthConfig(True, 2, 1, 15))
    manager = CameraManager(Settings((cfg,), "a"))
    a = depth("a", 100, number=5)
    b = depth("a", 200, number=5)
    assert manager._store("a", "depth", a, manager.depth_buffers["a"])
    assert not manager._store("a", "depth", b, manager.depth_buffers["a"])
    assert manager.depth_buffers["a"].latest().received_monotonic_ns == 100


def fake_video_profile(kind, fps=15):
    video = SimpleNamespace(width=lambda: 2, height=lambda: 1, fps=lambda: fps,
        format=lambda: 'rgb8' if kind == 1 else 'z16',
        get_intrinsics=lambda: SimpleNamespace(fx=1., fy=1., ppx=0., ppy=0.,
                                              model='none', coeffs=[0.] * 5))
    return SimpleNamespace(fps=video.fps, as_video_stream_profile=lambda: video)


def test_backend_rgb_depth_owns_memory_and_uses_sensor_scale(monkeypatch):
    from robot_integration.camera.backends.realsense import RealSenseBackend
    color_data = np.ones((1, 2, 3), np.uint8)
    depth_data = np.array([[0, 900]], np.uint16)
    class SDKFrame:
        def __init__(self, data): self.data = data
        def get_data(self): return self.data
        def get_frame_number(self): return 5
        def get_timestamp(self): return 12.5
        def get_frame_timestamp_domain(self): return "hardware_clock"
    color_sdk, depth_sdk = SDKFrame(color_data), SDKFrame(depth_data)
    class Device:
        def get_info(self, key): return "serial"
        def query_sensors(self): return []
        def first_depth_sensor(self): return SimpleNamespace(get_depth_scale=lambda: 0.0001)
    class Config:
        def enable_device(self, serial): pass
        def enable_stream(self, *args): pass
    class Pipeline:
        def __init__(self, context): pass
        def start(self, config):
            return SimpleNamespace(get_stream=fake_video_profile, get_device=Device)
        def try_wait_for_frames(self, timeout):
            return True, SimpleNamespace(get_color_frame=lambda: color_sdk, get_depth_frame=lambda: depth_sdk)
        def stop(self): pass
    rs = SimpleNamespace(context=lambda: SimpleNamespace(query_devices=lambda: [Device()]),
                         camera_info=SimpleNamespace(serial_number=1), option=SimpleNamespace(inter_cam_sync_mode=0),
                         stream=SimpleNamespace(color=1, depth=2), format=SimpleNamespace(rgb8=3, z16=4),
                         config=Config, pipeline=Pipeline)
    monkeypatch.setitem(sys.modules, "pyrealsense2", rs)
    backend = RealSenseBackend(CameraConfig("a", "serial", 2, 1, 15, depth=DepthConfig(True, 2, 1, 15)))
    backend.open()
    try:
        sample = backend.read_samples()
        assert sample.color.image.shape == (1, 2, 3)
        assert sample.depth.depth_scale_m == 0.0001
        assert sample.depth.image.dtype == np.uint16 and not sample.depth.image.flags.writeable
        depth_data[0, 1] = 7
        assert sample.depth.image[0, 1] == 900
    finally:
        backend.close()


def test_rgbd_and_depth_consumers_share_one_manager():
    class Fake:
        def __init__(self, cfg): self.cfg, self.number = cfg, 0
        def open(self): pass
        def close(self): pass
        def read_samples(self, timeout_s):
            time.sleep(.005)
            self.number += 1
            now = time.monotonic_ns()
            return CameraSamples(color(self.cfg.name, now, self.number), depth(self.cfg.name, now, self.number))
    cfg = tuple(CameraConfig(n, n, 2, 1, 30, depth=DepthConfig(True, 2, 1, 30)) for n in ("a", "b", "c"))
    manager = CameraManager(Settings(cfg, "a", max_age_ms=500, max_skew_ms=100), Fake)
    manager.start()
    try:
        deadline = time.monotonic() + 2
        rgbd = RGBDCameraAPI(manager)
        while rgbd.latest_frameset() is None and time.monotonic() < deadline:
            time.sleep(.005)
        group = rgbd.latest_frameset()
        assert set(group.frames) == {"a", "b", "c"}
        assert all(pair.color.format == "rgb8" and pair.depth.format == "z16" for pair in group.frames.values())
        assert DepthCameraAPI(manager).latest_frameset() is not None
        assert manager.latest_frameset() is not None
        assert all(h.frames > 0 and h.depth_frames > 0 for h in manager.get_health().values())
    finally:
        manager.stop()


def test_rgbd_rejects_out_of_tolerance_and_incomplete_configuration():
    from robot_integration.camera.manager import CameraHealth
    configs = tuple(CameraConfig(n, n, 2, 1, 30, depth=DepthConfig(True, 2, 1, 30)) for n in ("a", "b"))
    manager = CameraManager(Settings(configs, "a", max_age_ms=100, max_skew_ms=20))
    manager._health = {n: CameraHealth(True, 0, 0, None) for n in ("a", "b")}
    t = 1_000_000_000
    for n in ("a", "b"):
        manager.buffers[n].push(color(n, t))
    manager.depth_buffers["a"].push(depth("a", t))
    manager.depth_buffers["b"].push(depth("b", t + 21_000_000))
    assert RGBDCameraAPI(manager).latest_frameset(now_ns=t + 30_000_000) is None
    partial = CameraManager(Settings((configs[0], CameraConfig("b", "b", 2, 1, 30)), "a"))
    assert DepthCameraAPI(partial).latest_frameset() is None
    assert RGBDCameraAPI(partial).latest_frameset() is None


def test_align_to_color_requires_both_streams_and_marks_output(monkeypatch, tmp_path):
    from robot_integration.camera.backends.realsense import RealSenseBackend
    cfg = {"devices": [{"name": "a", "serial": "s"}], "default_profile": "test",
           "profiles": {"test": {"defaults": {"width": 2, "height": 1, "fps": 15,
               "enable_color": False, "depth": {"enabled": True, "align_to_color": True}}}},
           "sync": {"reference": "a"}}
    path = tmp_path / "config.yaml"
    path.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="requires both"):
        load_settings(path)
    calls = []
    class SDKFrame:
        def __init__(self, data): self.data = data
        def get_data(self): return self.data
        def get_frame_number(self): return 3
        def get_timestamp(self): return 10.0
        def get_frame_timestamp_domain(self): return "hardware_clock"
    color_frame = SDKFrame(np.ones((1, 2, 3), np.uint8))
    depth_frame = SDKFrame(np.ones((1, 2), np.uint16))
    frames = SimpleNamespace(get_color_frame=lambda: color_frame, get_depth_frame=lambda: depth_frame)
    class Device:
        def get_info(self, key): return "s"
        def query_sensors(self): return []
        def first_depth_sensor(self): return SimpleNamespace(get_depth_scale=lambda: 0.001)
    class Config:
        def enable_device(self, serial): pass
        def enable_stream(self, *args): pass
    class Pipeline:
        def __init__(self, context): pass
        def start(self, config): return SimpleNamespace(get_stream=fake_video_profile, get_device=Device)
        def try_wait_for_frames(self, timeout): return True, frames
        def stop(self): pass
    class Align:
        def __init__(self, target): calls.append(("align", target))
        def process(self, value): calls.append(("process", value)); return value
    rs = SimpleNamespace(context=lambda: SimpleNamespace(query_devices=lambda: [Device()]),
                         camera_info=SimpleNamespace(serial_number=1), option=SimpleNamespace(inter_cam_sync_mode=0),
                         stream=SimpleNamespace(color=1, depth=2), format=SimpleNamespace(rgb8=3, z16=4),
                         config=Config, pipeline=Pipeline, align=Align)
    monkeypatch.setitem(sys.modules, "pyrealsense2", rs)
    backend = RealSenseBackend(CameraConfig("a", "s", 2, 1, 15, depth=DepthConfig(True, 2, 1, 15, True)))
    backend.open()
    try:
        result = backend.read_samples()
        assert result.depth.aligned_to == "color"
        assert calls == [("align", 1), ("process", frames)]
    finally:
        backend.close()


def test_depth_profile_mismatch_stops_pipeline_and_clears_state(monkeypatch):
    from robot_integration.camera.backends.realsense import RealSenseBackend
    calls = []
    class Device:
        def get_info(self, key): return "s"
        def query_sensors(self): return []
    class Config:
        def enable_device(self, serial): pass
        def enable_stream(self, *args): calls.append(args)
    class Pipeline:
        def __init__(self, context): pass
        def start(self, config): return SimpleNamespace(get_stream=lambda kind: fake_video_profile(kind, fps=5))
        def stop(self): calls.append("stopped")
    rs = SimpleNamespace(context=lambda: SimpleNamespace(query_devices=lambda: [Device()]),
                         camera_info=SimpleNamespace(serial_number=1), option=SimpleNamespace(inter_cam_sync_mode=0),
                         stream=SimpleNamespace(color=1, depth=2), format=SimpleNamespace(rgb8=3, z16=4),
                         config=Config, pipeline=Pipeline)
    monkeypatch.setitem(sys.modules, "pyrealsense2", rs)
    backend = RealSenseBackend(CameraConfig("a", "s", 2, 1, 15, enable_color=False,
                                           depth=DepthConfig(True, 480, 270, 15)))
    with pytest.raises(RuntimeError, match="requested depth 15 FPS"):
        backend.open()
    assert (2, 480, 270, 4, 15) in calls
    assert calls[-1] == "stopped"
    assert backend.active_depth_fps is None
    with pytest.raises(RuntimeError, match="not open"):
        backend.read_samples()

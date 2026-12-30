import time
from dataclasses import replace
import numpy as np
import pytest
from robot_integration.camera.buffer import FrameBuffer
from robot_integration.camera.manager import CameraManager
from robot_integration.camera.synchronizer import FrameSynchronizer
from robot_integration.camera.acquisition import configure_free_run
from robot_integration.information.camera import CameraSamples, DepthFrame, Frame
from robot_integration.parameters.camera import CameraConfig, DepthConfig, Settings, load_settings


def frame(name, ts, number=1):
    return Frame(name, np.zeros((2, 2, 3), dtype=np.uint8), number, float(number), "hardware_clock", ts, 1)


def test_bounded_buffer_and_matching():
    a, b = FrameBuffer(2), FrameBuffer(2)
    a.push(frame("a", 1_000_000_000))
    b.push(frame("b", 980_000_000))
    b.push(frame("b", 1_010_000_000, 2))
    b.push(frame("b", 1_025_000_000, 3))
    assert b.overwritten == 1
    sync = FrameSynchronizer({"a": a, "b": b}, "a", 100, 20)
    matched = sync.match(a.latest(), now_ns=1_030_000_000)
    assert matched.frames["b"].number == 2
    assert matched.skew_ns["b"] == 10_000_000
    assert sync.match(a.latest(), now_ns=1_200_000_000) is None
    assert FrameSynchronizer({"a": a, "b": b}, "a", 100, 5).match(a.latest(), now_ns=1_030_000_000) is None


def test_matching_filters_before_ranking_and_does_not_fall_back_across_reconnect():
    b = FrameBuffer(4)
    ref = frame("a", 1_000_000_000)
    b.push(frame("b", 981_000_000))  # closer, but expired
    usable = frame("b", 1_030_000_000, 2)
    b.push(usable)
    sync = FrameSynchronizer({"b": b}, "a", 100, 50)
    matched = sync.match(ref, now_ns=1_090_000_000)
    assert matched is not None and matched.frames["b"] is usable
    b.push(replace(usable, generation=2, received_monotonic_ns=1_080_000_000))
    assert sync.match(ref, now_ns=1_090_000_000) is None


def test_free_run_configures_supported_sensors():
    class Sensor:
        def __init__(self, supported):
            self.supported = supported
            self.calls = []
        def supports(self, option):
            return self.supported
        def set_option(self, option, value):
            self.calls.append((option, value))
    sensors = [Sensor(True), Sensor(False)]
    class Device:
        def query_sensors(self):
            return sensors
    class RS:
        class option:
            inter_cam_sync_mode = "mode"
    configure_free_run(Device(), RS)
    assert sensors[0].calls == [("mode", 0)]
    assert sensors[1].calls == []


def test_example_requires_serials():
    with pytest.raises(ValueError, match="serial"):
        load_settings("configs/cameras/cameras.example.yaml")


def test_manager_capture_and_stop():
    class Fake:
        def __init__(self, cfg):
            self.cfg, self.n = cfg, 0
        def open(self): pass
        def close(self): pass
        def read_samples(self, timeout_s):
            time.sleep(0.005)
            self.n += 1
            return CameraSamples(color=frame(self.cfg.name, time.monotonic_ns(), self.n))
    configs = tuple(CameraConfig(name, name, 2, 2, 30) for name in ("a", "b"))
    manager = CameraManager(Settings(configs, "a"), Fake)
    manager.start()
    try:
        assert manager.wait_until_ready(1)
        result = manager.latest_frameset()
        assert set(result.frames) == {"a", "b"}
        assert all(h.connected for h in manager.get_health().values())
    finally:
        manager.stop()
    assert manager.latest_frameset() is None


def test_cameras_start_independently_and_reconnect_after_open_failure():
    instances = []
    class Fake:
        def __init__(self, cfg):
            self.cfg, self.closed, self.opens, self.reads = cfg, False, 0, 0
            instances.append(self)
        def open(self):
            self.opens += 1
            if self.cfg.name == "b" and self.opens == 1:
                raise RuntimeError("unavailable")
        def close(self):
            self.closed = True
        def read_samples(self, timeout_s):
            time.sleep(0.005)
            self.reads += 1
            return CameraSamples(color=frame(self.cfg.name, time.monotonic_ns(), self.reads))
    configs = tuple(CameraConfig(n, n, 2, 2, 30) for n in ("a", "b"))
    manager = CameraManager(Settings(configs, "a"), Fake)
    manager.start()
    try:
        assert manager.wait_until_ready(1)
        deadline = time.monotonic() + 1
        while instances[1].opens < 2 and time.monotonic() < deadline:
            time.sleep(0.005)
        assert instances[0].opens == 1
        assert instances[1].opens == 2
        assert all(h.connected for h in manager.get_health().values())
    finally:
        manager.stop()
    assert all(x.closed for x in instances)


def test_consecutive_timeouts_reopen_only_that_camera():
    class Fake:
        def __init__(self, cfg): self.cfg, self.opens, self.reads = cfg, 0, 0
        def open(self): self.opens += 1
        def close(self): pass
        def read_samples(self, timeout_s):
            self.reads += 1
            if self.cfg.name == "a" and self.opens == 1 and self.reads > 1:
                # After initial progress, repeated timeouts mark the stream
                # stalled; recovery then gets the documented first-frame grace.
                time.sleep(.11)
                raise TimeoutError("no frame")
            time.sleep(.005)
            return CameraSamples(color=frame(self.cfg.name, time.monotonic_ns(), self.reads))
    configs = (CameraConfig("a", "a", 2, 2, 30), CameraConfig("b", "b", 2, 2, 30))
    manager = CameraManager(Settings(configs, "b", read_timeout_ms=20), Fake)
    manager.start()
    try:
        assert manager.wait_until_ready(1)
        deadline = time.monotonic() + 5
        while manager.backends["a"].opens < 2 and time.monotonic() < deadline:
            time.sleep(.005)
        assert manager.backends["a"].opens == 2
        assert manager.backends["b"].opens == 1
        assert manager.get_health()["a"].timeouts >= manager._MAX_CONSECUTIVE_TIMEOUTS
    finally:
        manager.stop()


def test_repeated_old_frame_reopens_after_monotonic_no_progress_window():
    class Fake:
        def __init__(self, cfg): self.cfg, self.opens = cfg, 0
        def open(self): self.opens += 1
        def close(self): pass
        def read_samples(self, timeout_s):
            time.sleep(.003)
            return CameraSamples(color=frame(self.cfg.name, 1_000_000_000, 1))
    backend = None
    def factory(cfg):
        nonlocal backend
        backend = Fake(cfg)
        return backend
    config = CameraConfig("a", "a", 2, 2, 30)
    manager = CameraManager(Settings((config,), "a", read_timeout_ms=1), factory)
    manager.start()
    try:
        deadline = time.monotonic() + 1
        while backend.opens < 2 and time.monotonic() < deadline:
            time.sleep(.005)
        assert backend.opens >= 2
        assert manager.get_health()["a"].errors >= 1
    finally:
        manager.stop()


@pytest.mark.parametrize("frozen_stream", ["color", "depth"])
def test_rgbd_reopens_when_either_enabled_stream_stops_progressing(frozen_stream):
    class Fake:
        def __init__(self, cfg): self.cfg, self.opens, self.reads = cfg, 0, 0
        def open(self): self.opens += 1
        def close(self): pass
        def read_samples(self, timeout_s):
            self.reads += 1
            time.sleep(.003)
            now = time.monotonic_ns()
            color_index = 1 if frozen_stream == "color" else self.reads
            depth_index = 1 if frozen_stream == "depth" else self.reads
            color = Frame(self.cfg.name, np.zeros((1, 1, 3), dtype=np.uint8), color_index,
                          float(color_index), "hardware_clock", now, 1)
            depth = DepthFrame(self.cfg.name, np.zeros((1, 1), dtype=np.uint16), depth_index,
                               float(depth_index), "hardware_clock", now, 1, .001)
            return CameraSamples(color=color, depth=depth)
    config = CameraConfig("a", "a", 2, 2, 30, depth=DepthConfig(enabled=True))
    manager = CameraManager(Settings((config,), "a", read_timeout_ms=1), Fake)
    manager.start()
    try:
        deadline = time.monotonic() + 1
        while manager.backends["a"].opens < 2 and time.monotonic() < deadline:
            time.sleep(.005)
        assert manager.backends["a"].opens >= 2
    finally:
        manager.stop()


def test_rgbd_ready_requires_both_enabled_streams():
    import threading

    allow_depth = threading.Event()
    color_received = threading.Event()

    class Fake:
        def __init__(self, cfg): self.cfg, self.number = cfg, 0
        def open(self): pass
        def close(self): pass
        def read_samples(self, timeout_s):
            time.sleep(.005)
            self.number += 1
            now = time.monotonic_ns()
            color_received.set()
            color = frame(self.cfg.name, now, self.number)
            depth = (DepthFrame(self.cfg.name, np.zeros((1, 1), dtype=np.uint16),
                                self.number, float(self.number), "hardware_clock", now, 1, .001)
                     if allow_depth.is_set() else None)
            return CameraSamples(color=color, depth=depth)

    config = CameraConfig("a", "a", 2, 2, 30, depth=DepthConfig(enabled=True))
    manager = CameraManager(Settings((config,), "a"), Fake)
    manager.start()
    try:
        assert color_received.wait(1)
        deadline = time.monotonic() + 1
        while manager.get_health()["a"].frames == 0 and time.monotonic() < deadline:
            time.sleep(.005)
        assert manager.get_health()["a"].connected and not manager.get_health()["a"].ready
        allow_depth.set()
        deadline = time.monotonic() + 1
        while not manager.get_health()["a"].ready and time.monotonic() < deadline:
            time.sleep(.005)
        assert manager.get_health()["a"].ready
    finally:
        manager.stop()


def test_stop_retains_live_thread_until_it_exits():
    import threading
    blocked = threading.Event()
    entered = threading.Event()
    class Fake:
        def __init__(self, cfg): self.cfg = cfg
        def open(self): pass
        def close(self): pass
        def read_samples(self, timeout_s):
            entered.set()
            blocked.wait()
            return CameraSamples(color=frame(self.cfg.name, time.monotonic_ns(), 1))
    config = CameraConfig("a", "a", 2, 2, 30)
    manager = CameraManager(Settings((config,), "a", read_timeout_ms=1), Fake)
    manager.start()
    assert entered.wait(1)
    with pytest.raises(RuntimeError, match="resources remain in use"):
        manager.stop()
    assert len(manager._threads) == 1 and manager._threads[0].is_alive()
    with pytest.raises(RuntimeError, match="already started"):
        manager.start()
    blocked.set()
    manager.stop()
    assert manager._threads == []


def test_manager_context_manager_starts_and_stops():
    import time as _time
    class Fake:
        def __init__(self, cfg):
            self.cfg = cfg
        def open(self):
            pass
        def close(self):
            pass
        def read_samples(self, timeout_s):
            _time.sleep(0.005)
            return CameraSamples(color=frame(self.cfg.name, _time.monotonic_ns(), 1))
    configs = tuple(CameraConfig(name, name, 2, 2, 30) for name in ("a",))
    with CameraManager(Settings(configs, "a"), Fake) as manager:
        assert manager.wait_until_ready(1)
    assert manager.latest_frameset() is None
    # close() is an alias so Rig can treat every component uniformly
    manager2 = CameraManager(Settings(configs, "a"), Fake)
    manager2.start()
    manager2.close()
    assert manager2.latest_frameset() is None


def test_auto_configuration_deterministic_and_refuses_ambiguity():
    import importlib.util
    spec = importlib.util.spec_from_file_location("configure_cameras", "tools/configure_cameras.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    devices = [{"name": "Intel RealSense D405", "serial": "z"},
               {"name": "Intel RealSense D435i", "serial": "head"},
               {"name": "Intel RealSense D405", "serial": "a"}]
    config = module.make_config(devices)
    assert [c["serial"] for c in config["devices"]] == ["head", "a", "z"]
    with pytest.raises(ValueError, match="exactly"):
        module.make_config(devices[:-1])
    with pytest.raises(ValueError, match="unique"):
        module.make_config([devices[0], devices[1], {"name": "D405", "serial": "z"}])


def test_requested_fps_is_passed_to_sdk_and_checked(monkeypatch):
    import sys
    from types import SimpleNamespace
    from robot_integration.camera.backends.realsense import RealSenseBackend
    calls = []
    class Device:
        def get_info(self, key): return "serial"
        def query_sensors(self): return []
    class Config:
        def enable_device(self, serial): calls.append(("device", serial))
        def enable_stream(self, *args): calls.append(("stream", args))
    class Pipeline:
        def __init__(self, context): pass
        def start(self, config):
            video = SimpleNamespace(width=lambda: 424, height=lambda: 240, fps=lambda: 15,
                format=lambda: 'rgb8', get_intrinsics=lambda: SimpleNamespace(
                    fx=1., fy=1., ppx=0., ppy=0., model='none', coeffs=[0.] * 5))
            return SimpleNamespace(get_stream=lambda kind: SimpleNamespace(
                fps=video.fps, as_video_stream_profile=lambda: video))
        def stop(self): calls.append(("stop",))
    fake_rs = SimpleNamespace(
        context=lambda: SimpleNamespace(query_devices=lambda: [Device()]),
        camera_info=SimpleNamespace(serial_number="serial_number"),
        option=SimpleNamespace(inter_cam_sync_mode="sync"),
        stream=SimpleNamespace(color="color"), format=SimpleNamespace(rgb8="rgb8"),
        config=Config, pipeline=Pipeline,
    )
    monkeypatch.setitem(sys.modules, "pyrealsense2", fake_rs)
    backend = RealSenseBackend(CameraConfig("cam", "serial", 424, 240, 15))
    backend.open()
    assert ("stream", ("color", 424, 240, "rgb8", 15)) in calls
    assert backend.active_fps == 15
    assert backend.active_profiles["color"]["width"] == 424
    backend.close()
    assert backend.active_fps is None
    bad = RealSenseBackend(CameraConfig("cam", "serial", 424, 240, 30))
    with pytest.raises(RuntimeError, match="requested 30 FPS"):
        bad.open()


def test_timeout_does_not_stop_worker_and_frame_recovers():
    import threading
    timed_out = threading.Event()
    resume = threading.Event()
    class Fake:
        def __init__(self, cfg): self.cfg, self.calls = cfg, 0
        def open(self): pass
        def close(self): pass
        def read_samples(self, timeout_s):
            self.calls += 1
            if self.calls == 1:
                timed_out.set()
                raise TimeoutError("brief interruption")
            resume.wait(1)
            time.sleep(0.002)
            return CameraSamples(color=frame(self.cfg.name, time.monotonic_ns(), self.calls))
    manager = CameraManager(Settings((CameraConfig("a", "a", 2, 2, 30),), "a"), Fake)
    manager.start()
    try:
        assert timed_out.wait(1)
        deadline = time.monotonic() + 1
        while manager.get_health()["a"].timeouts < 1 and time.monotonic() < deadline:
            time.sleep(0.001)
        health = manager.get_health()["a"]
        assert health.connected and not health.ready and not health.stalled and health.timeouts == 1
        resume.set()
        assert manager.wait_until_ready(1)
        health = manager.get_health()["a"]
        assert health.connected and health.ready and not health.stalled and health.timeouts == 1
    finally:
        resume.set()
        manager.stop()


def test_realsense_timeout_is_not_a_fatal_sdk_exception():
    from robot_integration.camera.backends.realsense import RealSenseBackend
    class Pipeline:
        def try_wait_for_frames(self, timeout_ms): return False, None
    backend = RealSenseBackend(CameraConfig("a", "a", 2, 2, 30))
    backend._pipeline = Pipeline()
    with pytest.raises(TimeoutError):
        backend.read_samples(0.01)


def test_named_profiles_share_devices_and_merge_overrides(tmp_path):
    path = tmp_path / 'cameras.yaml'
    path.write_text('''
devices:
  - {name: a, serial: "serial-a"}
  - {name: b, serial: "serial-b"}
default_profile: color
sync: {reference: a, max_skew_ms: 30}
profiles:
  color:
    defaults: {width: 424, height: 240, fps: 30}
  rgbd:
    defaults:
      width: 424
      height: 240
      fps: 15
      depth: {enabled: true, width: 480, height: 270, fps: 15}
    overrides:
      b: {width: 480, depth: {align_to_color: true}}
    sync: {max_skew_ms: 100}
''')
    color = load_settings(path)
    assert color.cameras[0].fps == 30 and not color.cameras[0].depth.enabled
    rgbd = load_settings(path, profile='rgbd')
    assert rgbd.cameras[1].serial == 'serial-b'
    assert rgbd.cameras[1].width == 480
    assert rgbd.cameras[1].depth.width == 480 and rgbd.cameras[1].depth.align_to_color
    assert rgbd.max_skew_ms == 100
    with pytest.raises(ValueError, match='Unknown camera profile'):
        load_settings(path, profile='missing')


def test_old_camera_config_is_rejected(tmp_path):
    path = tmp_path / 'legacy.yaml'
    path.write_text('cameras: [{name: a, serial: "s", width: 424, height: 240, fps: 30}]\nsync: {reference: a}\n')
    with pytest.raises(ValueError, match='requires devices and profiles'):
        load_settings(path)

from types import SimpleNamespace

import pytest

pytest.importorskip('client.robots.base_robot')
from ml_collections import ConfigDict
from adapters.openrail import body_robot, whole_body
from robot_integration.parameters.camera import CameraConfig, CameraRoles, Settings


@pytest.fixture
def rig(monkeypatch):
    calls = []
    names = ('head', 'left', 'right')
    roles = CameraRoles(*names)
    settings = Settings(tuple(CameraConfig(n, n, 640, 480, 30) for n in names), 'head', roles=roles)

    def component(name):
        class Fake:
            def __init__(self, *args, **kwargs):
                calls.append(name + '.init')
            def start(self):
                calls.append(name + '.start')
            def stop(self):
                calls.append(name + '.stop')
            def finish(self):
                calls.append(name + '.finish')
            def close(self):
                calls.append(name + '.close')
        return Fake

    monkeypatch.setattr(body_robot, 'ControllerClient', component('status'))
    monkeypatch.setattr(body_robot, 'MotionSession', component('motion'))
    monkeypatch.setattr(whole_body, 'ClockMonitor', component('clock'))
    monkeypatch.setattr(whole_body, 'CameraManager', component('camera'))
    monkeypatch.setattr(whole_body, 'load_settings', lambda *_a, **_k: settings)
    monkeypatch.setattr(whole_body, 'current_process', lambda: SimpleNamespace(daemon=False))
    config = ConfigDict({'action_layout': {'arm': {'start': 0, 'end': 14, 'policy': 'gradual'}},
                         'observation_mode': 'whole_body', 'camera_config': '/unused.yaml'})
    return config, calls


def test_declared_whole_body_owns_one_reader_and_never_falls_back(rig, monkeypatch):
    config, calls = rig
    robot = body_robot.RobotBody(config)
    try:
        assert calls.count('status.init') == 1
        assert robot._whole_body_sync.status is robot.status_reader
        monkeypatch.setattr(robot._whole_body_sync, 'sample', lambda: SimpleNamespace(observation=None))
        assert robot.retrieve_observation() is None
    finally:
        robot.close()
        robot.close()
    first = calls.index('motion.finish')
    assert calls[first+1:first+5] == ['camera.stop', 'clock.stop', 'motion.close', 'status.close']
    assert calls.count('status.close') == 1


def test_partial_camera_start_is_rolled_back(rig, monkeypatch):
    config, calls = rig
    def fail(self):
        raise RuntimeError('camera startup fails')
    monkeypatch.setattr(whole_body.CameraManager, 'start', fail)
    with pytest.raises(RuntimeError, match='camera startup fails'):
        body_robot.RobotBody(config)
    assert calls[-4:] == ['camera.stop', 'clock.stop', 'motion.close', 'status.close']


def test_whole_body_motion_flag_is_rejected_before_opening_any_device(rig):
    config, calls = rig
    config.enable_motion = True
    with pytest.raises(ValueError, match='read-only'):
        body_robot.RobotBody(config)
    assert calls == []

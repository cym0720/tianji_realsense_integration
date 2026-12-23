from types import SimpleNamespace
import numpy as np
import pytest

pytest.importorskip('client.robots.base_robot', reason='OpenRAIL environment is not installed')
from ml_collections import ConfigDict
from adapters.openrail import body_robot


class FakeClient:
    def __init__(self, *args, **kwargs): self.snapshot = None
    def start(self): return self
    def get_snapshot(self, **kwargs): return self.snapshot
    def close(self): pass


class FakeMotion:
    def __init__(self, *args, **kwargs): self.sent = []
    def send(self, action, grippers=None): self.sent.append(('stream', action, grippers))
    def move_to(self, action, grippers=None): self.sent.append(('manual', action, grippers))
    def finish(self): self.sent.append(('finish',))
    def close(self): pass


def make_config():
    return ConfigDict({'action_layout': {'arm': {'start': 0, 'end': 14, 'policy': 'gradual'}},
                       'observation_fps': 30, 'max_state_age_s': .3, 'enable_motion': False})


def test_real_observation_mapping_and_staleness(monkeypatch):
    monkeypatch.setattr(body_robot, 'ControllerClient', FakeClient)
    monkeypatch.setattr(body_robot, 'MotionSession', FakeMotion)
    robot = body_robot.RobotBody(make_config())
    left = SimpleNamespace(positions_rad=tuple(range(7)), velocities_rad_s=(.1,)*7, error_code=0)
    right = SimpleNamespace(positions_rad=tuple(range(7, 14)), velocities_rad_s=(.2,)*7, error_code=0)
    grip = SimpleNamespace(position_raw=950, initialization_state=1, grasp_state=2)
    class Snapshot:
        arms={'left': left, 'right': right}
        grippers={'left': grip, 'right': grip}
        sequence=1
        connection_generation=1
        host_receive_ns=12345
        def device_is_fresh(self, group, side, age): return True
    robot._client.snapshot = Snapshot()
    try:
        obs = robot.retrieve_observation()
        np.testing.assert_allclose(obs['obs.state'], list(range(14)) + [.95, .95])
        np.testing.assert_allclose(obs['obs.velocity'], [.1]*7 + [.2]*7)
        assert obs['ref_timestamp'] == 12345
        assert obs['gripper.left']['position_raw'] == 950
        assert obs['gripper.right']['position_raw'] == 950
        robot.control_robot([0.] * 14 + [.95, 1.])
        assert robot._motion.sent[-1][2] == (.95, 1.)
        robot.execute_action({'gripper': [.95, 1.]})
        assert robot._motion.sent[-1][2] == [.95, 1.]
        robot._last_time = 0
        robot._client.snapshot.device_is_fresh = lambda group, side, age: group == 'arms' or side == 'left'
        assert robot.retrieve_observation() is None
        robot._last_time = 0
        robot._client.snapshot = None
        assert robot.retrieve_observation() is None and robot.current_state is None
        with pytest.raises(ValueError, match='expected'): robot.execute_action({'invalid': [0, 0]})
    finally: robot.close()

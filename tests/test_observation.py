from types import SimpleNamespace
import pytest
from robot_integration.information.camera import FrameSet, RGBDFrameSet
from robot_integration.information.observation import ObservationSampler


class Gripper:
    def __init__(self, timestamp, error=None): self.timestamp, self.error = timestamp, error
    def read_state(self):
        if self.error:
            raise RuntimeError(self.error)
        return SimpleNamespace(received_monotonic_ns=self.timestamp)


class Robot:
    def __init__(self, timestamp): self.timestamp = timestamp
    def get_state_nearest(self, arm, target, maximum):
        if abs(self.timestamp - target) > maximum * 1e9: return None
        return SimpleNamespace(received_monotonic_ns=self.timestamp, arm=arm)


def test_host_time_join_and_skew_rejection():
    target = 1_000_000_000
    cameras = SimpleNamespace(latest_frameset=lambda: FrameSet('ref', {'ref': SimpleNamespace(received_monotonic_ns=target)}, {'ref': 0}))
    grippers = {'left': Gripper(target-20_000_000), 'right': Gripper(target-30_000_000)}
    sampler = ObservationSampler(Robot(target-10_000_000), grippers, cameras, max_skew_s=.1)
    obs = sampler.sample()
    assert obs.reference_time_ns == target and obs.time_basis == 'host_receive_monotonic'
    assert obs.skew_ns['arm.left'] == -10_000_000 and obs.skew_ns['gripper.right'] == -30_000_000
    grippers['right'].timestamp = target - 200_000_000
    assert sampler.sample() is None
    grippers['right'].timestamp = target
    sampler.robot.timestamp = target - 200_000_000
    assert sampler.sample() is None


def test_requires_both_grippers_and_valid_skew():
    with pytest.raises(ValueError): ObservationSampler(None, {'left': Gripper(0)}, None)
    with pytest.raises(ValueError): ObservationSampler(None, {'left': Gripper(0), 'right': Gripper(0)}, None, max_skew_s=float('nan'))


def test_rgbd_reference_time_and_missing_camera():
    target = 2_000_000_000
    group = RGBDFrameSet('ref', target, {}, {}, {})
    cameras = SimpleNamespace(latest_frameset=lambda: group)
    grippers = {'left': Gripper(target), 'right': Gripper(target)}
    sampler = ObservationSampler(Robot(target), grippers, cameras)
    assert sampler.sample().reference_time_ns == target
    cameras.latest_frameset = lambda: None
    assert sampler.sample() is None


def test_failed_gripper_makes_observation_none_and_other_side_is_still_read(caplog):
    target = 3_000_000_000
    cameras = SimpleNamespace(latest_frameset=lambda: FrameSet('ref', {'ref': SimpleNamespace(received_monotonic_ns=target)}, {'ref': 0}))
    grippers = {'left': Gripper(target, error='left unavailable'), 'right': Gripper(target)}
    sampler = ObservationSampler(Robot(target), grippers, cameras)
    assert sampler.sample() is None
    assert 'left unavailable' in caplog.text
    grippers['left'].error = None
    assert sampler.sample() is not None


def test_required_controller_event_must_match_and_have_fresh_clock():
    import time
    from robot_integration.timing.frame_stream import FrameEvents
    target = time.monotonic_ns()
    cameras = SimpleNamespace(latest_frameset=lambda: FrameSet('ref', {'ref': SimpleNamespace(received_monotonic_ns=target)}, {'ref': 0}))
    grippers = {'left': Gripper(target), 'right': Gripper(target)}
    robot = SimpleNamespace(get_state_nearest=lambda arm, t, maximum: SimpleNamespace(received_monotonic_ns=target, frame_serial=42))
    events = FrameEvents()
    clock = SimpleNamespace(map_event=lambda stamp, now: target-1_000_000)
    sampler = ObservationSampler(robot, grippers, cameras, frame_events=events, controller_clock=clock,
                                 require_controller_event=True)
    assert sampler.sample() is None
    events.add(42, 1234)
    assert sampler.sample().controller_frame.mapped_to_host_poll_ns == 1_000_000
    clock.map_event = lambda stamp, now: None
    assert sampler.sample() is None
    clock.map_event = lambda stamp, now: target + 30_000_000
    assert sampler.sample() is None

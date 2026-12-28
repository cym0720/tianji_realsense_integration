from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from robot_integration.information.camera import Frame, FrameSet
from robot_integration.information.controller import parse_snapshot
from robot_integration.timing.clock_alignment import AffineClockMap
from robot_integration.timing.live_clock import ClockEstimate


def snapshot(seq, source, generation=1, *, missing=False):
    arm = dict(positions_rad=[0.0]*7, velocities_rad_s=[0.0]*7,
               frame_serial=seq, mode=0, error_code=0, controller_receive_ns=source)
    grip = dict(position_raw=500, initialization_state=1, grasp_state=1,
                controller_receive_ns=source)
    return parse_snapshot(dict(version=1, type='status', sequence=seq,
        controller_send_ns=source+1_000_000, arms=dict(left=arm, right=arm),
        grippers=dict(left=grip, right=None if missing else grip)),
        source+101_000_000, generation)


def test_whole_body_sync_uses_nearest_source_time_and_rejects_lost_device():
    from robot_integration.information.whole_body_sync import WholeBodySynchronizer
    target = 2_000_000_000
    frames = {name: Frame(name, np.zeros((1,1,3)), 1, 3.5, 'hardware_clock', target, 1)
              for name in ('head', 'left', 'right')}
    camera = SimpleNamespace(latest_frameset=lambda: FrameSet('head', frames, {}))
    history = [snapshot(1, target-102_000_000), snapshot(2, target-80_000_000)]
    status = SimpleNamespace(get_snapshot_history=lambda **kwargs: tuple(history))
    estimate = ClockEstimate(AffineClockMap(0,100_000_000,1., 0,8), target,
                             target-100_000_000, 2000, generation=1)
    clock = SimpleNamespace(ready_estimate=lambda *args, **kwargs: estimate,
                            health=lambda: SimpleNamespace(state=SimpleNamespace(value='sampling')))
    synchronizer = WholeBodySynchronizer(status, camera, clock, cameras=tuple(frames))
    result = synchronizer.sample(now_ns=target+30_000_000)
    assert result.observation.arms['left'].frame_serial == 1
    assert result.observation.timing['arm.left'].skew_ns == -2_000_000
    assert result.observation.timing['camera.head'].device_timestamp_ms == 3.5
    assert synchronizer.sample(now_ns=target+30_000_000).reasons == ('reference_frame_already_emitted',)
    frames['head'] = replace(frames['head'], number=2)
    history.append(snapshot(3, target-75_000_000, missing=True))
    result = synchronizer.sample(now_ns=target+30_000_000)
    assert result.observation is None and 'gripper.right' in result.reasons
    history.clear()
    assert synchronizer.sample(now_ns=target+30_000_000).observation is None
    history.append(snapshot(1, target-101_000_000, generation=2))
    assert synchronizer.sample(now_ns=target+30_000_000).reasons == ('reference_frame_before_controller_epoch',)


def test_clock_fit_excludes_samples_before_epoch():
    from robot_integration.timing.live_clock import LiveClock
    from robot_integration.timing.clock_alignment import ClockExchange
    clock = LiveClock(min_samples=3, min_span_ns=10)
    for i in range(100, 180, 10):
        clock.add(ClockExchange(i, i+11, i+11, i+2))
    assert clock.estimate(172, not_before_ns=151) is None
    assert clock.estimate(172, not_before_ns=150).mapping.samples_used == 3

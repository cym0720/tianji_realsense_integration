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


def test_causal_mode_never_uses_future_source_or_not_yet_received_packet():
    from robot_integration.information.whole_body_sync import WholeBodySynchronizer
    target = 2_000_000_000
    names = ('head', 'left', 'right')
    cameras = {name: Frame(name, np.zeros((1, 1, 3)), 1, 3.5, 'hardware_clock', target, 1)
               for name in names}
    rows = [snapshot(1, target-90_000_000)]  # maps 10 ms after reference
    clock = SimpleNamespace(ready_estimate=lambda *args, **kwargs:
        ClockEstimate(AffineClockMap(0, 100_000_000, 1., 0, 8), target, target-100_000_000, 2000))
    status = SimpleNamespace(get_snapshot_history=lambda **kwargs: tuple(rows))
    policies = []

    def get_frames(*, strategy='nearest'):
        policies.append(strategy)
        return FrameSet('head', cameras, {})

    source = SimpleNamespace(latest_frameset=get_frames)
    causal = WholeBodySynchronizer(status, source, clock, cameras=names, strategy='causal')
    offline = WholeBodySynchronizer(status, source, clock, cameras=names, strategy='nearest')
    assert causal.sample(now_ns=target+30_000_000).observation is None
    picked = offline.sample(now_ns=target+30_000_000).observation
    assert policies == ['causal', 'nearest']
    assert picked.timing['arm.left'].skew_ns == 10_000_000 and not picked.timing['arm.left'].reused
    cameras['head'] = replace(cameras['head'], number=2, received_monotonic_ns=target+1_000_000)
    picked = offline.sample(now_ns=target+30_000_000).observation
    assert picked.timing['arm.left'].reused and picked.timing['arm.right'].reused
    rows.append(replace(snapshot(2, target-101_000_000), host_receive_ns=target+40_000_000))
    assert causal.sample(now_ns=target+30_000_000).observation is None
    assert causal.sample(now_ns=target+41_000_000).observation.arms['left'].frame_serial == 2


def test_group_span_and_stream_identity_do_not_count_retimestamped_samples():
    from robot_integration.information.whole_body_sync import WholeBodySynchronizer
    t = 2_000_000_000
    frames = {n: Frame(n, np.zeros((1, 1, 3)), 1, 3.5, 'hardware_clock', t, 1)
              for n in ('head', 'left', 'right')}
    rows = [snapshot(999999, t-100_000_000)]
    camera = SimpleNamespace(latest_frameset=lambda: FrameSet('head', frames, {}))
    status = SimpleNamespace(get_snapshot_history=lambda **kw: tuple(rows))
    clock = SimpleNamespace(ready_estimate=lambda *a, **kw: ClockEstimate(
        AffineClockMap(0, 100_000_000, 1., 0, 8), t, t-100_000_000, 2000))
    sync = WholeBodySynchronizer(status, camera, clock, cameras=frames, max_camera_span_ns=100_000_000)
    frames['left'] = replace(frames['left'], received_monotonic_ns=t-90_000_000)
    frames['right'] = replace(frames['right'], received_monotonic_ns=t+90_000_000)
    assert sync.sample(now_ns=t+95_000_000).reasons == ('camera_group_span:camera.left:camera.right',)
    frames['left'] = replace(frames['left'], received_monotonic_ns=t)
    assert sync.sample(now_ns=t+95_000_000).observation is not None
    frames['head'] = replace(frames['head'], received_monotonic_ns=t+1_000_000)
    rows.append(snapshot(999999, t-99_000_000))
    assert sync.sample(now_ns=t+95_000_000).reasons == ('reference_frame_already_emitted',)
    frames['head'] = replace(frames['head'], generation=2)
    obs = sync.sample(now_ns=t+95_000_000).observation
    assert obs is not None and obs.timing['arm.left'].reused and obs.timing['arm.right'].reused
    assert obs.timing['camera.left'].reused and not obs.timing['camera.head'].reused
    frames['head'] = replace(frames['head'], number=2, received_monotonic_ns=t+2_000_000)
    rows.append(snapshot(0, t-98_000_000))
    obs = sync.sample(now_ns=t+95_000_000).observation
    assert obs is not None and obs.arms['left'].frame_serial == 0 and not obs.timing['arm.left'].reused


def test_clock_fit_excludes_samples_before_epoch():
    from robot_integration.timing.live_clock import LiveClock
    from robot_integration.timing.clock_alignment import ClockExchange
    clock = LiveClock(min_samples=3, min_span_ns=10)
    for i in range(100, 180, 10):
        clock.add(ClockExchange(i, i+11, i+11, i+2))
    assert clock.estimate(172, not_before_ns=151) is None
    assert clock.estimate(172, not_before_ns=150).mapping.samples_used == 3


def test_repeated_source_retains_first_receive_without_crossing_invalid_history():
    from robot_integration.information.whole_body_sync import WholeBodySynchronizer
    t = 2_000_000_000
    frames = {n: Frame(n, np.zeros((1, 1, 3)), 1, 3.5, 'hardware_clock', t, 1)
              for n in ('head', 'left', 'right')}
    first = snapshot(1, t-100_000_000)
    repeat = replace(first, sequence=3, controller_send_ns=first.controller_send_ns+10_000_000,
                     host_receive_ns=t+11_000_000)
    rows = [first, repeat]
    camera = SimpleNamespace(latest_frameset=lambda: FrameSet('head', frames, {}))
    status = SimpleNamespace(get_snapshot_history=lambda **kw: tuple(rows))
    clock = SimpleNamespace(ready_estimate=lambda *a, **kw: ClockEstimate(
        AffineClockMap(0, 100_000_000, 1., 0, 8), t, t-100_000_000, 2000))
    sync = WholeBodySynchronizer(status, camera, clock, cameras=frames)
    obs = sync.sample(now_ns=t+15_000_000).observation
    assert obs is not None
    assert obs.timing['arm.left'].host_receive_ns == first.host_receive_ns
    assert obs.timing['gripper.right'].controller_sequence == first.sequence

    # Do not cross a right-gripper outage to find an earlier copy.
    rows.insert(1, replace(snapshot(2, t-95_000_000, missing=True), host_receive_ns=t+6_000_000))
    frames['head'] = replace(frames['head'], number=2)
    obs = sync.sample(now_ns=t+15_000_000).observation
    assert obs is not None
    assert obs.timing['arm.left'].host_receive_ns == first.host_receive_ns
    assert obs.timing['gripper.right'].host_receive_ns == repeat.host_receive_ns

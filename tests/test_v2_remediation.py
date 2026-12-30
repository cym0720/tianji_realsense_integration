from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from robot_integration.diagnostics.business_acceptance import assess
from robot_integration.diagnostics.device_quality import analyze, load_capture
from robot_integration.diagnostics.segmented import SegmentedRecorder
from robot_integration.information.camera import Frame, FrameSet
from robot_integration.information.whole_body_sync import WholeBodySynchronizer
from robot_integration.parameters.camera import load_settings
from robot_integration.timing.clock_alignment import AffineClockMap
from robot_integration.timing.live_clock import ClockEstimate
from test_whole_body_sync import snapshot


def test_partial_evaluation_does_not_spend_new_samples():
    t = 2_000_000_000
    frames = {n: Frame(n, np.zeros((1, 1, 3)), 1, 3.5, 'hardware_clock', t, 1)
              for n in ('head', 'left', 'right')}
    statuses = [snapshot(1, t-100_000_000)]
    cam = SimpleNamespace(latest_frameset=lambda: FrameSet('head', frames, {}))
    status = SimpleNamespace(get_snapshot_history=lambda **kwargs: tuple(statuses))
    clock = SimpleNamespace(ready_estimate=lambda *a, **kw: ClockEstimate(
        AffineClockMap(0, 100_000_000, 1., 0, 8), t, t-100_000_000, 2000))
    join = WholeBodySynchronizer(status, cam, clock, cameras=frames)
    assert join.sample(now_ns=t+30_000_000).observation.business_valid
    for name in ('head', 'left'):
        frames[name] = replace(frames[name], number=2, received_monotonic_ns=t+20_000_000)
    statuses.append(snapshot(2, t-80_000_000))
    blocked = join.sample(now_ns=t+30_000_000).observation
    assert not blocked.business_valid and blocked.timing['camera.right'].reused
    assert join.last_complete_evaluation is not None and join.last_complete_evaluation[-1] == 2
    assert join.last_business_reference is not None and join.last_business_reference[-1] == 1
    frames['head'] = replace(frames['head'], number=3)
    frames['right'] = replace(frames['right'], number=2, received_monotonic_ns=t+20_000_000)
    assert join.sample(now_ns=t+30_000_000).observation.business_valid
    assert join.last_business_reference is not None and join.last_business_reference[-1] == 3


def test_business_profile_and_explicit_preview_are_distinct():
    cfg = 'configs/cameras/cameras.tianji.yaml'
    normal = load_settings(cfg)
    preview = load_settings(cfg, 'preview_usb2')
    assert normal.selected_profile == 'color'
    assert [(c.width, c.height, c.fps) for c in normal.cameras] == [(640, 480, 30)] * 3
    assert [(c.width, c.height) for c in preview.cameras] == [(424, 240)] * 3


def test_segmented_q234_and_failed_business_gate(tmp_path):
    r = SegmentedRecorder(tmp_path/'segments', capacity=10, segment_rows=1)
    r.record('status', dict(sequence=1, generation=1, receive_ns=4, snapshot_ns=3, decode_ns=5,
                            arms=dict(left=[1,3], right=[1,3]), grippers=dict(left=3,right=3),
                            gripper_initialized=dict(left=True,right=True)))
    r.record('camera', dict(channel='camera.a.color', receive_ns=5, generation=1, epoch=1, number=1))
    r.record('sample', dict(host_ns=6, reasons=['gripper.right']))
    r.close(metadata=dict(start_ns=0, end_ns=10, completed=True, max_age_ns=25,
                          camera_channels=['camera.a.color'], profile='color', config_sha256='example',
                          negotiated={'a': {'color': True}}))
    args = load_capture(tmp_path)
    assert analyze(*args, phases=[dict(name='phase', start_ns=3, end_ns=8)])['phases']['phase']['rejects'] == {'gripper.right': 1}
    result = assess(*args)
    assert result['capture_success'] and result['evidence_valid'] and not result['acceptance_passed']
    (tmp_path/'segments'/'00000001.jsonl').write_text('corrupt\n')
    with pytest.raises(ValueError, match='verification failed'):
        load_capture(tmp_path)

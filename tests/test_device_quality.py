import json
from types import SimpleNamespace

import pytest

from robot_integration.diagnostics import device_quality as quality


def test_q2_q3_q4_counts_and_phase_boundaries(tmp_path, capsys):
    camera = quality.CameraMetadata(capacity=8)
    for t, epoch, n in ((10, 1, 99), (20, 1, 101), (40, 2, 0), (49, 2, 1)):
        camera.record('right', 'depth', SimpleNamespace(received_monotonic_ns=t, generation=1,
            data_epoch=epoch, number=n, device_timestamp_ms=float(n), timestamp_domain='hardware_clock'))
    def status(t, seq, left, right, *, right_grip=True, generation=1):
        return dict(receive_ns=t, decode_ns=t+1, sequence=seq, generation=generation, snapshot_ns=t,
                    arms=dict(left=[left,t], right=right), grippers=dict(left=t, right=1),
                    gripper_initialized=dict(left=True, right=right_grip))
    meta = dict(start_ns=0, end_ns=50, max_age_ns=15, status_dropped=0, camera_dropped=0,
                camera_channels=['camera.right.depth', 'camera.left.depth'])
    rows = [status(10, 1, 999999, [90,10], right_grip=False), status(20, 3, 0, [90,10]),
            status(26, 4, 2, [90,10]), status(40, 1, 0, None, generation=2)]
    obs = [dict(host_ns=10, camera_span_ns=4, grippers_initialized=True, timing={'camera.right.depth': dict(reused=False, skew_ns=3)}),
           dict(host_ns=20, camera_span_ns=5, grippers_initialized=True, timing={'camera.right.depth': dict(reused=True, skew_ns=-3)}),
           dict(host_ns=21, camera_span_ns=4, grippers_initialized=False, timing={'camera.right.depth': dict(reused=False, skew_ns=3)}),
           dict(host_ns=40, reasons=['clock_not_ready_or_stale'])]
    phases = [dict(name='active', start_ns=0, end_ns=40), dict(name='recover', start_ns=40, end_ns=50)]
    (tmp_path / 'capture.json').write_text(json.dumps(meta))
    (tmp_path / 'phases.json').write_text(json.dumps(phases))
    for name, data in [('status', rows), ('camera', camera.rows), ('samples', obs)]:
        quality.write_jsonl(tmp_path / f'{name}.jsonl', data)
    assert quality.main([str(tmp_path), '--phases', str(tmp_path / 'phases.json')]) == 0
    report = json.loads(capsys.readouterr().out)['phases']
    active, recover = report['active'], report['recover']
    ch = active['channels']
    assert ch['arms.left']['new'] == 2 and ch['arms.left']['sequence_gaps'] == 1
    assert ch['arms.right']['repeat'] == ch['arms.right']['stale'] == 1
    assert ch['arms.right']['new'] == 0 and ch['arms.right']['max_no_progress_ns'] == 30
    assert ch['grippers.right']['uninitialized'] == 1 and ch['grippers.right']['stale'] == 2
    assert ch['camera.right.depth']['sequence_gaps'] == 1
    assert ch['camera.left.depth']['no_progress_windows_ns'] == [[0, 40]]
    assert active['status_envelopes']['sequence_gaps'] == 1
    assert active['complete_observations'] == 3 and active['non_reused_observations'] == 2
    assert active['non_reused_initialized_observations'] == 1
    assert recover['rejects'] == {'clock_not_ready_or_stale': 1}
    assert recover['channels']['camera.right.depth']['sequence_gaps'] == 0
    assert recover['channels']['arms.right']['missing'] == 1
    all_phases = quality.analyze(meta, rows, camera.rows, obs)['phases']['all']
    assert all_phases['channels']['camera.right.depth']['epoch_changes'] == 1
    assert not quality.analyze(dict(meta, status_dropped=1), rows, camera.rows, obs)['capture_loss_free']
    with pytest.raises(ValueError, match='non-overlapping'):
        quality.analyze(meta, rows, camera.rows, obs, [*phases, dict(name='bad', start_ns=49, end_ns=50)])


def test_empty_capture_is_not_usable_or_proof_of_loss_free_recording():
    meta = dict(start_ns=0, end_ns=10, max_age_ns=5, status_dropped=0, camera_dropped=0,
                camera_channels=['camera.head.color'])
    result = quality.analyze(meta, [], [], [])
    assert result['capture_usable'] is False
    assert result['phases']['all']['status_envelopes']['new'] == 0

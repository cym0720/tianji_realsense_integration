from pathlib import Path
from threading import Event

import pytest

from robot_integration.diagnostics import segmented
from robot_integration.diagnostics.segment_audit import audit


def row(n):
    return dict(sequence=n, generation=1, receive_ns=n*2, arms=dict(left=[n,n], right=[n,n]),
                grippers=dict(left=n,right=n), gripper_initialized=dict(left=True,right=True))


def test_cross_segment_gap_and_payload_hash(tmp_path):
    p = tmp_path/'capture'
    r = segmented.SegmentedRecorder(p, capacity=8, segment_rows=2)
    for n in (1, 2, 4, 5):
        assert r.record('status', row(n))
    r.close(metadata=dict(start_ns=0, end_ns=11))
    result = audit(p)
    assert result['segments'] == 2 and result['capture_loss_free']
    for name in ('status', 'arms.left', 'arms.right'):
        assert result['channels'][name]['boundary_discontinuities'] == 1
        assert result['channels'][name]['missing_values'] == 1
    assert result['channels']['grippers.left']['boundary_comparisons'] == 1
    assert result['channels']['grippers.left']['missing_values'] == 0
    (p/'00000001.jsonl').write_text('corrupted\n')
    with pytest.raises(ValueError, match='verification failed'):
        audit(p)


def test_queue_saturation_and_io_failure_are_separate(monkeypatch, tmp_path):
    p = tmp_path/'capture'
    started, release = Event(), Event()
    real_open = Path.open
    def broken(path, *args, **kwargs):
        if path.name == '00000000.partial':
            started.set()
            assert release.wait(3)
            raise OSError('simulated disk failure')
        return real_open(path, *args, **kwargs)
    monkeypatch.setattr(Path, 'open', broken)
    r = segmented.SegmentedRecorder(p, capacity=1, segment_rows=1)
    assert r.record('status', row(1))
    try:
        assert started.wait(3)
        assert r.record('status', row(2))
        assert not r.record('status', row(3))
    finally:
        release.set()
        out = r.close(metadata=dict(start_ns=0,end_ns=8))
    assert out['attempted']['status'] == 3
    assert out['dropped']['status'] == 1 and out['failed']['status'] == 2
    assert not audit(p)['capture_loss_free']

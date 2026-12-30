from dataclasses import asdict
from io import StringIO
import pytest

from robot_integration.timing.clock_alignment import AffineClockMap
from robot_integration.timing.status_alignment import analyze, read_writes


def test_exact_status_write_pairing_does_not_bridge_a_gap():
    csv = StringIO('# overwritten=0\n# contention_dropped=0\n'
        'event,at_us,duration_us,generation,id,sequence\n'
        'status_write_complete,1000,12,3,8,1\n'
        'status_write_failed,2000,12,3,8,2\n'
        'status_write_complete,3000,12,3,8,3\n'
        'status_write_complete,4000,12,2,8,2\n')
    rows, loss = read_writes(csv, (8, 3))
    received = [dict(generation=9, sequence=i, receive_ns=t, decode_ns=t+20)
                for i, t in [(1, 1_000_120), (2, 2_000_120), (3, 3_000_180), (4, 4_000_200)]]
    mapping = dict(mapping=asdict(AffineClockMap(0, 100, 1.0, 5, 3)),
                   controller_from_ns=0, controller_to_ns=3_100_000, min_rtt_ns=100)
    result = analyze(rows, received, generation=9, clock=mapping, loss=loss)
    assert result['alignment']['matched'] == 2
    assert result['alignment']['host_only'] == 2
    assert result['alignment']['jitter_ns'] is None
    assert result['alignment']['minimum_ns'] == 20
    assert result['decode_duration_ns']['max'] == 20
    assert analyze(rows, received, generation=9, clock=None, loss=loss)['alignment']['matched'] == 0
    assert not analyze(rows, received, generation=9, clock=mapping,
                       loss={'overwritten': 1, 'contention_dropped': 0})['trace_complete']
    expired = dict(mapping, controller_to_ns=2_000_000)
    result = analyze(rows, received, generation=9, clock=expired, loss=loss)
    assert result['outside_clock_window'] == 1 and result['alignment']['matched'] == 1
    assert result['alignment']['host_only'] == 2
    assert result['sequence_only']['paired'] == 2


def test_missing_or_nonzero_recorder_counters_do_not_mean_lossless():
    row = dict(generation=1, sequence=9, receive_ns=2000, decode_ns=2100)
    for loss in ({}, {'overwritten': 0}, {'overwritten': 0, 'contention_dropped': 2}):
        result = analyze([(9, 1000)], [row], generation=1, clock=None, loss=loss)
        assert not result['trace_complete']
        assert result['sequence_only']['paired'] == 1
        assert result['alignment']['minimum_ns'] is None


def test_malformed_records_are_not_silently_dropped():
    trace = 'event,at_us,duration_us,generation,id,sequence\n'
    with pytest.raises(ValueError):
        read_writes(StringIO(trace + 'status_write_complete,1,2,1,7,3,extra\n'), (7, 1))
    with pytest.raises(ValueError):
        analyze([(9, 1000)], [dict(generation=True, sequence=9, receive_ns=2000, decode_ns=2100)],
                generation=1, clock=None, loss={})

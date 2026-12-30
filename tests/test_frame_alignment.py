import pytest
from robot_integration.timing.clock_alignment import AffineClockMap
from robot_integration.timing.frame_alignment import compare_frame_times


def test_same_serial_event_comparison_uses_clock_map():
    mapping = AffineClockMap(1000, 100, 0.9, 0, 10)
    result = compare_frame_times([(1, 1000), (2, 2000), (3, 3000)],
                                 [(1, 130), (2, 1020), (4, 100)], mapping)
    assert result.matched == 2 and result.minimum_ns == 20
    assert result.maximum_ns == 30 and result.median_ns == 25
    with pytest.raises(ValueError): compare_frame_times([(1, 1000), (1, 2000)], [(1, 100)], mapping)
    with pytest.raises(ValueError): compare_frame_times([(1, 1000)], [(9, 100)], mapping)


def test_single_epoch_pairing_counts_duplicates_conflicts_and_unmatched():
    mapping = AffineClockMap(0, 0, 1., 0, 8)
    result = compare_frame_times(
        [(1, 0), (1, 0), (2, 100), (3, 200), (4, 300), (6, 500)],
        [(2, 201), (1, 1), (1, 1), (4, 310), (4, 325), (5, 470)], mapping,
    )
    assert result.matched == 2 and result.p95_ns == 96 and result.p99_ns == 100
    assert result.controller_duplicates == result.host_duplicates == 1
    assert result.conflicting_ids == (4,)
    assert result.controller_only == 2 and result.host_only == 1
    assert result.jitter_ns == {'count': 1, 'p50': 100., 'p95': 100., 'p99': 100., 'p999': 100., 'max': 100.}


def test_ambiguous_host_reception_never_claims_a_latency_sample():
    mapping = AffineClockMap(0, 0, 1., 0, 8)
    with pytest.raises(ValueError, match='conflict'):
        compare_frame_times([(1, 0)], [(1, 1), (1, 101)], mapping)


def test_each_segment_requires_its_own_clock_map_and_identity():
    from robot_integration.timing.frame_alignment import FrameEvent, compare_frame_epochs
    first, second = ('boot1', 1), ('boot2', 1)
    maps = {first: AffineClockMap(0, 10, 1., 0, 8), second: AffineClockMap(0, 20, 1., 0, 8)}
    source = [FrameEvent(first, 999999, 10), FrameEvent(second, 999999, 5)]
    host = [FrameEvent(first, 999999, 21), FrameEvent(second, 999999, 26), FrameEvent(first, 0, 22)]
    reports = compare_frame_epochs(source, host, maps)
    assert reports[first].matched == reports[second].matched == 1
    assert reports[first].host_only == 1 and reports[second].host_only == 0
    assert reports[first].minimum_ns == reports[second].minimum_ns == 1
    assert reports[first].jitter_ns is None
    partial = compare_frame_epochs(source, host, {first: maps[first]})
    assert partial[first].matched == 1 and partial[first].mean_ns == 1
    assert partial[second].reason == 'missing_clock_map' and partial[second].matched == 0
    assert partial[second].unmapped_pairs == 1 and partial[second].median_ns is None


def test_jitter_does_not_bridge_a_sequence_gap():
    mapping = AffineClockMap(0, 0, 1., 0, 8)
    assert compare_frame_times([(1, 0), (3, 10)], [(1, 20), (3, 50)], mapping).jitter_ns is None

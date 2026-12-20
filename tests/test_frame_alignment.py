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

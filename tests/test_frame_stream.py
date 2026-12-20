import pytest
from robot_integration.timing.frame_stream import FrameEvents


def test_frame_store_bounds_duplicates_and_clock_restart():
    events = FrameEvents(capacity=2)
    events.add(1, 100)
    events.add(1, 101)
    assert events.get(1) == 100
    events.add(2, 102)
    events.add(3, 103)
    assert events.get(1) is None and events.get(2) == 102
    events.add(1, 5)
    assert events.get(2) is None and events.get(1) == 5
    with pytest.raises(ValueError): events.add(1_000_001, 10)

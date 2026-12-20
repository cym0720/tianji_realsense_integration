import pytest
from robot_integration.timing.clock_alignment import ClockExchange, best_exchange, fit_clock_map


def test_clock_offset_and_bounded_network_uncertainty():
    sample = ClockExchange(1000, 2100, 2110, 1030)
    assert sample.offset_ns == -1090
    assert sample.network_rtt_ns == 20 and sample.uncertainty_ns == 10
    assert sample.to_host_ns(2500) == 1410
    assert best_exchange([ClockExchange(1000, 2100, 2110, 1050), sample]) is sample


def test_clock_exchange_rejects_invalid_timestamps():
    with pytest.raises(ValueError): ClockExchange(100, 500, 600, 101)
    with pytest.raises(ValueError): ClockExchange(100, 500, 499, 101)
    with pytest.raises(ValueError): best_exchange([])


def test_fit_detects_relative_clock_rate_and_maps_events():
    samples = [ClockExchange(1_000_000_000 + i*900_000_000 - 1000,
                             2_000_000_000 + i*1_000_000_000,
                             2_000_000_000 + i*1_000_000_000,
                             1_000_000_000 + i*900_000_000 + 1000)
               for i in range(5)]
    mapping = fit_clock_map(samples)
    assert mapping.host_ns_per_controller_ns == pytest.approx(.9)
    assert mapping.to_host_ns(7_000_000_000) == 5_500_000_000
    assert mapping.max_fit_residual_ns == 0

import pytest
from robot_integration.timing.measurement import Measurement, summarize
from robot_integration.timing.clock_alignment import ClockExchange
from robot_integration.diagnostics.timing_report import build_report


def test_statistics_and_validation():
    assert summarize([1, 2, 3])['p50'] == 2
    assert summarize([1, 2, 3])['p95'] == pytest.approx(2.9)
    with pytest.raises(ValueError): summarize([])
    with pytest.raises(ValueError): Measurement('rtt', float('nan'), 'ms')


def test_report_is_table_and_distinguishes_residual():
    samples = [ClockExchange(i*1_000_000_000+100, i*1_000_000_000+10,
                             i*1_000_000_000+20, i*1_000_000_000+140) for i in range(5)]
    report = build_report(samples, [], {'started_utc':'test', 'hostname':'md', 'platform':'linux', 'revision':'abc'})
    assert '| 网络往返时间（含首次建连） | 5 |' in report
    assert '| 网络往返时间（不含首次） | 4 |' in report
    assert '不是独立验证或真实同步精度' in report

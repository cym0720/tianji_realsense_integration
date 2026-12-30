"""Reusable measurement samples and descriptive statistics."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Measurement:
    name: str
    value: float
    unit: str

    def __post_init__(self):
        if not self.name or not self.unit or not math.isfinite(self.value):
            raise ValueError('measurement requires a name, unit and finite value')


def summarize(values):
    """Linear-interpolated percentiles; no accuracy claim is implied."""
    data = sorted(float(v) for v in values)
    if not data or not all(math.isfinite(v) for v in data):
        raise ValueError('finite samples required')
    def percentile(p):
        index = (len(data) - 1) * p
        lower = math.floor(index)
        upper = math.ceil(index)
        return data[lower] + (data[upper] - data[lower]) * (index - lower)
    return {'count': len(data), 'p50': percentile(.5), 'p95': percentile(.95),
            'p99': percentile(.99), 'p999': percentile(.999), 'max': data[-1]}

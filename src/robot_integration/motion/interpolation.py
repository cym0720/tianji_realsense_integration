"""Hardware-independent smoothstep trajectory generation.

This module only generates numeric samples. It does not check mechanical
limits, collision constraints, controller timing, or execute robot motion.
"""
from __future__ import annotations

import math
import numbers

import numpy as np


# Bound both point count and total returned array storage (times + positions).
_MAX_POINTS = 1_000_000
_MAX_OUTPUT_BYTES = 128 * 1024 * 1024


def smoothstep_interpolate(start, end, duration_s: float, fps: int) -> tuple[np.ndarray, np.ndarray]:
    """Generate a cubic smoothstep path between equally shaped numeric values.

    Returns ``(times_s, points)``. Both arrays include exact start and end
    samples; ``points`` has shape ``(sample_count, *start.shape)``. The blend
    is ``u*u*(3 - 2*u)``, giving zero theoretical velocity at both endpoints.
    The number of intervals is ``ceil(duration_s * fps)`` and timestamps span
    exactly ``[0, duration_s]``.

    This is trajectory generation only; callers remain responsible for
    mechanical safety and any motion execution.
    """
    if (isinstance(duration_s, (bool, np.bool_)) or
            not isinstance(duration_s, numbers.Real) or
            not math.isfinite(float(duration_s)) or float(duration_s) <= 0):
        raise ValueError("duration_s must be a positive finite number")
    if isinstance(fps, (bool, np.bool_)) or not isinstance(fps, numbers.Integral) or fps <= 0:
        raise ValueError("fps must be a positive integer")

    def numeric_array(value, name):
        arr = np.asarray(value)
        if (not np.issubdtype(arr.dtype, np.number) or
                np.issubdtype(arr.dtype, np.complexfloating) or
                np.issubdtype(arr.dtype, np.bool_)):
            raise ValueError(f"{name} must contain real numeric values")
        try:
            result = np.asarray(arr, dtype=np.float64)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"{name} must contain real numeric values") from exc
        if not np.all(np.isfinite(result)):
            raise ValueError(f"{name} must contain only finite values")
        return result

    start_arr = numeric_array(start, "start")
    end_arr = numeric_array(end, "end")
    if start_arr.shape != end_arr.shape:
        raise ValueError("start and end must have identical shapes")
    if start_arr.size == 0:
        raise ValueError("start and end must not be empty")

    scaled = float(duration_s) * int(fps)
    if not math.isfinite(scaled) or scaled > _MAX_POINTS - 1:
        raise ValueError("requested trajectory exceeds the sample limit")
    intervals = max(1, math.ceil(scaled))
    count = intervals + 1
    element_count = math.prod(start_arr.shape) if start_arr.shape else 1
    output_bytes = (count + count * element_count) * np.dtype(np.float64).itemsize
    if output_bytes > _MAX_OUTPUT_BYTES:
        raise ValueError("requested trajectory exceeds the output memory limit")

    times = np.linspace(0.0, float(duration_s), count, dtype=np.float64)
    phase = times / float(duration_s)
    blend = phase * phase * (3.0 - 2.0 * phase)
    with np.errstate(over="ignore", invalid="ignore"):
        delta = end_arr - start_arr
        points = start_arr + blend.reshape((count,) + (1,) * start_arr.ndim) * delta
    if not np.all(np.isfinite(points)):
        raise ValueError("start/end values are too large to interpolate safely in float64")
    points[0] = start_arr
    points[-1] = end_arr
    return times, points


__all__ = ["smoothstep_interpolate"]

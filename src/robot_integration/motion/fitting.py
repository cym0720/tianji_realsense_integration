"""Polynomial least-squares fitting for sampled position trajectories."""

from __future__ import annotations

import operator

import numpy as np


def fit_polynomial(times_s, positions, query_s, degree=4):
    """Fit each position dimension independently and evaluate its derivatives.

    Times are centered and scaled to the unit interval before constructing the
    least-squares system. The returned tuple contains position, velocity, and
    acceleration arrays, each with shape ``[len(query_s), positions.shape[1]]``.

    Queries must lie within the sampled time interval; this function does not
    extrapolate. Derivatives are expressed in units per second and per second
    squared, respectively. Least-squares fitting need not pass through the
    samples and can overshoot; this function does not check limits, collisions,
    controller timing, or suitability for motion execution.
    """
    if isinstance(degree, (bool, np.bool_)):
        raise ValueError("degree must be a non-negative integer")
    try:
        degree = operator.index(degree)
    except TypeError as exc:
        raise ValueError("degree must be a non-negative integer") from exc
    if degree < 0:
        raise ValueError("degree must be a non-negative integer")

    try:
        times = np.asarray(times_s, dtype=float)
        values = np.asarray(positions, dtype=float)
        query = np.asarray(query_s, dtype=float)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("times_s, positions, and query_s must be numeric") from exc

    if times.ndim != 1 or times.size == 0:
        raise ValueError("times_s must be a non-empty 1D array")
    if values.ndim != 2 or values.shape[0] != times.size or values.shape[1] == 0:
        raise ValueError("positions must have shape [len(times_s), D] with D > 0")
    if query.ndim != 1:
        raise ValueError("query_s must be a 1D array")
    if not (np.isfinite(times).all() and np.isfinite(values).all() and np.isfinite(query).all()):
        raise ValueError("times_s, positions, and query_s must contain only finite values")
    if times.size > 1 and not np.all(np.diff(times) > 0):
        raise ValueError("times_s must be strictly increasing")
    if times.size < degree + 1:
        raise ValueError("at least degree + 1 sample times are required")
    if query.size and (np.any(query < times[0]) or np.any(query > times[-1])):
        raise ValueError("query_s must lie within the sampled time range")

    center = times[0] + (times[-1] - times[0]) / 2.0
    scale = (times[-1] - times[0]) / 2.0
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("sample times must span a finite, non-zero interval")

    normalized_times = (times - center) / scale
    normalized_query = (query - center) / scale
    design = np.vander(normalized_times, N=degree + 1, increasing=True)
    coefficients, _, rank, _ = np.linalg.lstsq(design, values, rcond=None)
    if rank != degree + 1:
        raise ValueError("polynomial design matrix is rank deficient")

    query_design = np.vander(normalized_query, N=degree + 1, increasing=True)
    fitted = query_design @ coefficients

    first_coefficients = np.arange(1, degree + 1, dtype=float)[:, None] * coefficients[1:]
    second_coefficients = (
        np.arange(2, degree + 1, dtype=float)[:, None]
        * np.arange(1, degree, dtype=float)[:, None]
        * coefficients[2:]
    )
    if degree:
        first_design = np.vander(normalized_query, N=degree, increasing=True)
        velocity = (first_design @ first_coefficients) / scale
    else:
        velocity = np.zeros_like(fitted)
    if degree >= 2:
        second_design = np.vander(normalized_query, N=degree - 1, increasing=True)
        acceleration = (second_design @ second_coefficients) / (scale * scale)
    else:
        acceleration = np.zeros_like(fitted)
    if not all(np.isfinite(x).all() for x in (fitted, velocity, acceleration)):
        raise ValueError("fitted values or derivatives are not finite")
    return fitted, velocity, acceleration

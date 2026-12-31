"""Validate a reviewed Reset route without opening a device or granting motion.

A review is external evidence, not something this module can generate. The
caller must acquire the current synchronized feedback from its own session.
"""
import time

import numpy as np

from .box600_reset_plan import plan
from .pi05_box600 import finite


def reviewed_route(report, mapping, review, *, mapping_sha256, now_ns=None):
    if not isinstance(review, dict) or not str(review.get('source') or '').strip():
        raise ValueError('Reset blocked: missing path review')
    for key, value in (
        ('preset_sha256', report['preset'].get('sha256')),
        ('controller_limit_sha256', report.get('controller_limit_sha256')),
        ('mapping_sha256', mapping_sha256),
    ):
        if not isinstance(value, str) or len(value) != 64 or review.get(key) != value:
            raise ValueError(f'Reset blocked: review does not match {key}')
    stamp = report['observation_timestamp_ns']
    now = time.monotonic_ns() if now_ns is None else now_ns
    if report.get('feedback_kind') != 'live' or type(stamp) is not int or not 0 <= now-stamp <= 300_000_000:
        raise ValueError('Reset blocked: fresh dual-arm feedback required')
    duration, fps = review.get('segment_duration_s'), review.get('fps')
    if not isinstance(duration, (int, float)) or isinstance(duration, bool) or not isinstance(fps, int) or isinstance(fps, bool):
        raise ValueError('Reset blocked: missing reviewed timing')
    duration = float(duration)
    fps = int(fps)
    baseline = plan(report, mapping, duration, fps)
    current = np.asarray(baseline['current_rad'])
    target = np.asarray(baseline['target_rad'])
    start = finite(review.get('start_rad'), (14,))
    tolerance = finite(review.get('start_tolerance_rad'), (14,))
    if np.any(tolerance < 0) or np.any(np.abs(current-start) > tolerance):
        raise ValueError('Reset blocked: actual pose outside reviewed starting corridor')
    end = finite(review.get('target_rad'), (14,))
    if not np.allclose(target, end, atol=1e-9, rtol=0):
        raise ValueError('Reset blocked: converted target differs from reviewed target')
    waypoints = review.get('waypoints_rad')
    if not isinstance(waypoints, list) or len(waypoints) > 16:
        raise ValueError('Reset blocked: missing or invalid reviewed waypoints')
    from robot_integration.motion.interpolation import smoothstep_interpolate

    limits = finite([[r['limit_min_rad'], r['limit_max_rad']] for r in report['axes']], (14, 2))
    endpoints = [current, *[finite(w, (14,)) for w in waypoints], target]
    matrix = np.stack([start, *endpoints])
    if np.any(matrix < limits[:, 0]) or np.any(matrix > limits[:, 1]):
        raise ValueError('Reset blocked: reviewed route outside installed limits')
    segments = [smoothstep_interpolate(a, b, duration, fps) for a, b in zip(endpoints, endpoints[1:])]
    return {'executable': False, 'review_source': review['source'], 'target_rad': target.tolist(),
            'segments': [{'time_s': ts.tolist(), 'joint_samples_rad': qs.tolist()} for ts, qs in segments]}

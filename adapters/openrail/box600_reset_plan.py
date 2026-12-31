"""Offline joint-space Reset preview. Never connects to or commands a robot."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from robot_integration.motion.interpolation import smoothstep_interpolate
from .pi05_box600 import finite
from .box600_reset_preview import preview


def plan(report, mapping, duration_s, fps) -> dict[str, Any]:
    if not isinstance(mapping.get('source'), str) or not mapping['source'].strip():
        raise ValueError('provide a reviewed joint mapping source')
    order = mapping.get('source_order', [])
    if len(order) != 14 or any(type(i) is not int for i in order) or sorted(order) != list(range(14)):
        raise ValueError('invalid joint permutation')
    signs = finite(mapping.get('signs'), (14,))
    zeros = finite(mapping.get('zeros_rad'), (14,))
    if not np.all(np.abs(signs) == 1):
        raise ValueError('invalid joint signs')
    rows = report['axes']
    current = finite([row['current_rad'] for row in rows], (14,))
    ref = finite(report['preset']['joints_rad'], (14,))
    limits = finite([[row['limit_min_rad'], row['limit_max_rad']] for row in rows], (14, 2))
    target = np.empty(14)
    target[order] = (ref - zeros) * signs
    endpoints = np.stack((current, target))
    if np.any(limits[:, 0] >= limits[:, 1]) or np.any(endpoints < limits[:, 0]) or np.any(endpoints > limits[:, 1]):
        raise ValueError('snapshot or mapped target outside installed joint limits')
    if not math.isfinite(duration_s) or duration_s <= 0 or fps <= 0 or duration_s * fps > 10000:
        raise ValueError('invalid preview sampling budget')
    times, points = smoothstep_interpolate(current, target, duration_s, fps)
    return dict(executable=False, label='仅预览；不是控制器轨迹文件',
                checks_not_performed=['live start validation', 'collision and path review', 'execution timing'],
                observation_timestamp_ns=report['observation_timestamp_ns'], preset=report['preset'],
                controller_limit_sha256=report['controller_limit_sha256'], mapping_source=mapping['source'],
                axes=[row['axis'] for row in rows], current_rad=current.tolist(), target_rad=target.tolist(),
                time_s=times.tolist(), joint_samples_rad=points.tolist())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('trajectory', 'controller-ini', 'record-dir', 'joint-map', 'output'):
        p.add_argument('--' + name, type=Path, required=True)
    p.add_argument('--duration-s', type=float, required=True)
    p.add_argument('--fps', type=int, required=True)
    a = p.parse_args()
    raw_map = a.joint_map.read_bytes()
    result = plan(preview(a.trajectory, a.controller_ini, a.record_dir), json.loads(raw_map), a.duration_s, a.fps)
    result['mapping_sha256'] = hashlib.sha256(raw_map).hexdigest()
    with a.output.open('x', encoding='utf-8') as f:
        json.dump(result, f, ensure_ascii=False, allow_nan=False)


if __name__ == '__main__':
    main()

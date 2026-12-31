"""Build a reference-only Reset review from saved evidence. No device I/O."""
import argparse
import json
from pathlib import Path

import numpy as np

from .pi05_box600 import finite, load_reset


def review(reference, feedback, limits, mapping):
    ref = finite(reference['joints_rad'], (14,))
    current = finite(feedback, (14,))
    limits = finite(limits, (14, 2))
    if np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError('invalid installed limits')
    target = None
    if mapping is not None:
        source = mapping.get('source')
        order = mapping.get('source_order', list(range(14)))
        signs = finite(mapping['signs'], (14,))
        zeros = finite(mapping['zeros_rad'], (14,))
        if (not isinstance(source, str) or not source.strip() or
                not isinstance(order, list) or any(type(i) is not int for i in order) or
                sorted(order) != list(range(14)) or not np.isin(signs, [-1, 1]).all()):
            raise ValueError('mapping requires documented source, joint permutation, and +/-1 signs')
        target = np.empty(14)
        target[order] = (ref - zeros) * signs
    axes = []
    for i in range(14):
        low, high = limits[i]
        q = None if target is None else float(target[i])
        axes.append(dict(axis=f"{'left' if i < 7 else 'right'}.J{i % 7 + 1}",
                         current_rad=float(current[i]), limits_rad=[float(low), float(high)],
                         controller_target_rad=q, delta_rad=None if q is None else q - float(current[i]),
                         target_in_limits=None if q is None else bool(low <= q <= high)))
    reasons = ['execution not exposed by preview', 'motion path and live start not validated']
    if mapping is None:
        reasons.append('joint axis direction and zero mapping not provided; limit comparison withheld')
    elif not all(row['target_in_limits'] for row in axes):
        reasons.append('mapped target exceeds installed position limits')
    return dict(executable=False, reference=reference, mapping_source=None if mapping is None else mapping['source'],
                feedback_kind='saved snapshot, not current live feedback', blocked_by=reasons, axes=axes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('trajectory', 'feedback', 'limits'):
        parser.add_argument('--'+key, type=Path, required=True)
    parser.add_argument('--joint-mapping', type=Path)
    a = parser.parse_args()
    result = review(load_reset(a.trajectory), json.loads(a.feedback.read_text())['start_feedback_rad'],
                    json.loads(a.limits.read_text()),
                    None if a.joint_mapping is None else json.loads(a.joint_mapping.read_text()))
    result['feedback_source'] = str(a.feedback.resolve())
    result['limits_source'] = str(a.limits.resolve())
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()

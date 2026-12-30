"""Independent Q4 gate; collection success is not business acceptance."""
import argparse
import json
from pathlib import Path

from .device_quality import load_capture


def assess(meta, status, cameras, observations):
    capture = (meta.get('completed') is True and not meta.get('error') and
               all(meta.get(key, 0) == 0 for key in ('status_dropped', 'camera_dropped', 'sample_dropped')))
    expected = set(meta.get('camera_channels', ()))
    present = {row['channel'] for row in cameras}
    software = (meta.get('config_sha256') and meta.get('profile') and meta.get('negotiated'))
    interval = (type(meta.get('start_ns')) is int and type(meta.get('end_ns')) is int and
                meta['start_ns'] < meta['end_ns'])
    evidence = bool(capture and interval and status and expected and expected == present and observations and software)
    reasons = []
    if not evidence:
        reasons.append('missing_or_incomplete_capture_evidence')
    span = meta.get('camera_span_limit_ns')
    if type(span) is not int or span <= 0:
        reasons.append('camera_group_span_limit_missing')
    # Short smoke tests cannot be promoted to a sustained 30-minute result.
    duration = meta['end_ns'] - meta['start_ns'] if interval else 0
    if duration < 1800 * 10**9:
        reasons.append('window_shorter_than_30_minutes')
    if duration > 3600 * 10**9:
        reasons.append('window_longer_than_supported_capture')
    versions = meta.get('version_combination') or {}
    if not isinstance(versions, dict) or not all(versions.get(key) for key in (
            'md_source', 'controller_binary_sha256', 'controller_sdk_sha256', 'camera_config_sha256')):
        reasons.append('verified_version_combination_missing')
    rates = []
    if evidence and duration <= 3600 * 10**9:
        start = meta['start_ns']
        bins = [0] * (duration // 10**9)
        required = {'arm.left', 'arm.right', 'gripper.left', 'gripper.right'} | {
            name.removesuffix('.color') for name in expected}
        last_reference = -1
        for row in observations:
            n = (row['host_ns'] - start) // 10**9
            timing = row.get('timing', {})
            reference = row.get('reference_ns')
            if (0 <= n < len(bins) and type(reference) is int and last_reference < reference
                    and row.get('business_valid') is True and set(timing) == required
                    and not any(p['reused'] for p in timing.values())
                    and 0 <= row['camera_span_ns']
                    and (type(span) is not int or row['camera_span_ns'] <= span)):
                bins[n] += 1
                last_reference = reference
        rates = bins
        if not rates or min(rates) < 30:
            reasons.append('at_least_one_full_second_below_30_valid_observations')
    return dict(capture_success=capture, evidence_valid=evidence, acceptance_passed=not reasons,
                gate_scope='Q4_only_not_V2_acceptance', reasons=reasons,
                full_seconds=len(rates), minimum_business_fps=min(rates, default=None),
                rate_includes_unbounded_camera_span=type(span) is not int)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    args = parser.parse_args(argv)
    try:
        report = assess(*load_capture(args.capture))
    except (OSError, ValueError, KeyError, TypeError) as exc:
        report = dict(capture_success=False, evidence_valid=False, acceptance_passed=False,
                      reasons=[f'invalid evidence: {exc}'])
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['acceptance_passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())

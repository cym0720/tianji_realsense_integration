"""Q2–Q4: replay a read-only MD diagnostic capture, optionally by phase.

Phase files contain a list of {name, start_ns, end_ns}; bounds use the
capture host's monotonic clock, not wall time or controller time.
"""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import threading
from typing import Any

from ..timing.measurement import summarize
from .segmented import iter_rows


class CameraMetadata:
    """Bounded accepted-frame metadata only; never retain pixel buffers."""
    def __init__(self, capacity=65536):
        self.rows = []
        self.dropped = 0
        self.capacity = capacity
        self.lock = threading.Lock()

    @staticmethod
    def row(name, stream, frame):
        return dict(channel=f'camera.{name}.{stream}', receive_ns=frame.received_monotonic_ns,
                   generation=frame.generation, epoch=frame.data_epoch, number=frame.number,
                   device_timestamp_ms=frame.device_timestamp_ms, timestamp_domain=frame.timestamp_domain)

    def record(self, name, stream, frame):
        row = self.row(name, stream, frame)
        with self.lock:
            if len(self.rows) < self.capacity:
                self.rows.append(row)
            else:
                self.dropped += 1


def read_jsonl(path):
    with path.open(encoding='utf-8') as stream:
        return [json.loads(line) for line in stream]


def write_jsonl(path, rows):
    with path.open('x', encoding='utf-8') as stream:
        for row in rows:
            print(json.dumps(row, ensure_ascii=False), file=stream)


def _series(rows, start, end, ceiling, *, modulus=None, count_gaps=False):
    keys = ('valid', 'missing', 'stale', 'uninitialized', 'before_reinitialization', 'repeat', 'new', 'baselines', 'epoch_changes', 'out_of_order')
    result: dict[str, int] = dict.fromkeys(keys, 0)
    sequence_gaps = 0
    previous, previous_epoch = None, None
    progress = [start]
    for host, epoch, value, state in sorted(rows, key=lambda r: r[0]):
        if state != 'valid':
            result[state] += 1
            continue
        result['valid'] += 1
        if previous_epoch != epoch:
            result['epoch_changes'] += int(previous_epoch is not None)
            result['baselines'] += 1
            previous, previous_epoch = value, epoch
            progress.append(host)
            continue
        delta = value - previous
        if modulus is not None:
            delta = (delta + modulus // 2) % modulus - modulus // 2
        if delta > 0:
            result['new'] += 1
            if count_gaps:
                sequence_gaps += delta - 1
            previous = value
            progress.append(host)
        else:
            result['repeat' if delta == 0 else 'out_of_order'] += 1
    progress.append(end)
    gaps = [(a, b) for a, b in zip(progress, progress[1:]) if b - a > ceiling]
    return dict(result, sequence_gaps=sequence_gaps if count_gaps else None,
                  new_hz=result['new'] * 1e9 / (end - start),
                  max_no_progress_ns=max(b - a for a, b in zip(progress, progress[1:])),
                  no_progress_windows_ns=gaps)


def analyze(meta, status, cameras, observations, phases=None) -> dict[str, Any]:
    start, end = meta['start_ns'], meta['end_ns']
    status = sorted(status, key=lambda row: row['receive_ns'])
    phases = [{'name': 'all', 'start_ns': start, 'end_ns': end}] if phases is None else phases
    reports, last = {}, start
    if type(start) is not int or type(end) is not int or start >= end or not phases:
        raise ValueError('invalid capture interval or empty phases')
    for item in phases:
        name, a, b = item['name'], item['start_ns'], item['end_ns']
        if (not isinstance(name, str) or not name or name in reports or
                any(type(v) is not int for v in (a, b)) or not last <= a < b <= end):
            raise ValueError('phases must be ordered, unique, non-overlapping and inside capture')
        last = b
        inside = lambda stamp: a <= stamp < b
        rows = defaultdict(list)
        envelopes = []
        decode = []
        boundaries = {}
        for row in status:
            at = row['receive_ns']
            if at >= b:
                continue
            if inside(at):
                envelopes.append((at, row['generation'], row['sequence'], 'valid'))
                decode.append(row['decode_ns'] - at)
            for side in ('left', 'right'):
                for group in ('arms', 'grippers'):
                    raw = row[group][side]
                    value, stamp = (raw if raw is not None else (None, None)) if group == 'arms' else (raw, raw)
                    state = ('missing' if stamp is None else
                             'stale' if row['snapshot_ns'] - stamp > meta['max_age_ns'] else 'valid')
                    if group == 'grippers':
                        raw_state = row.get('gripper_state', {}).get(side)
                        initialized = (raw_state['initialization_state'] == 1 if raw_state is not None else
                                       row.get('gripper_initialized', {}).get(side) is True)
                        key = (row['generation'], side)
                        boundary = max(boundaries.get(key, -1), row.get('gripper_init_barriers', {}).get(side, -1))
                        if stamp is not None and not initialized:
                            state = 'uninitialized'
                            boundary = max(boundary, row['snapshot_ns'])
                        elif state == 'valid' and stamp <= boundary:
                            state = 'before_reinitialization'
                        boundaries[key] = boundary
                    if inside(at):
                        rows[f'{group}.{side}'].append((at, row['generation'], value, state))
        for row in cameras:
            if inside(row['receive_ns']):
                rows[row['channel']].append((row['receive_ns'], (row['generation'], row['epoch']), row['number'], 'valid'))
        channels = {}
        for label in ('arms.left', 'arms.right', 'grippers.left', 'grippers.right', *meta['camera_channels']):
            arm = label.startswith('arms.')
            channels[label] = _series(rows[label], a, b, meta['max_age_ns'],
                                     modulus=1_000_000 if arm else None,
                                     count_gaps=arm or label.startswith('camera.'))
        rejects = Counter()
        complete = strict = initialized = 0
        spans = []
        skews = defaultdict(list)
        for observation in observations:
            if not inside(observation['host_ns']):
                continue
            if 'reasons' in observation:
                rejects.update(observation['reasons'])
                continue
            complete += 1
            if observation['timing'] and not any(point['reused'] for point in observation['timing'].values()):
                strict += 1
                initialized += observation.get('business_valid', observation.get('grippers_initialized')) is True
            spans.append(observation['camera_span_ns'])
            for label, point in observation['timing'].items():
                skews[label].append(point['skew_ns'])
        reports[name] = dict(start_ns=a, end_ns=b, channels=channels,
            status_envelopes=_series(envelopes, a, b, meta['max_age_ns'], count_gaps=True),
            host_decode_ns=summarize(decode) if decode else None,
            complete_observations=complete, non_reused_observations=strict,
            non_reused_observation_fps=strict * 1e9 / (b - a), rejects=dict(rejects),
            business_valid_observations=initialized, business_valid_observation_fps=initialized * 1e9 / (b - a),
            non_reused_initialized_observations=initialized,
            non_reused_initialized_observation_fps=initialized * 1e9 / (b - a),
            camera_span_ns=summarize(spans) if spans else None,
            signed_skew_ns={label: summarize(values) for label, values in skews.items()})
    recorder_loss_free = not meta.get('error') and meta['status_dropped'] == meta['camera_dropped'] == meta.get('sample_dropped', 0) == 0
    return dict(metadata=meta, capture_loss_free=recorder_loss_free,
                capture_usable=bool(recorder_loss_free and status and cameras), phases=reports)


def load_capture(directory):
    directory = Path(directory)
    segmented = directory if (directory / 'manifest.json').is_file() else directory / 'segments'
    if (segmented / 'manifest.json').is_file():
        manifest = json.loads((segmented / 'manifest.json').read_text())
        meta = dict(manifest['metadata'])
        if not meta.get('camera_channels'):
            raise ValueError('segmented capture has no declared camera channels')
        sources = {'status': [], 'camera': [], 'sample': []}
        for _, source, row in iter_rows(segmented):
            if source not in sources:
                raise ValueError(f'unknown capture source {source}')
            sources[source].append(row)
        meta.update(status_dropped=manifest['dropped'].get('status', 0),
                    camera_dropped=manifest['dropped'].get('camera', 0),
                    sample_dropped=manifest['dropped'].get('sample', 0))
        if manifest['error'] or any(manifest['failed'].values()) or not meta.get('completed'):
            meta['error'] = meta.get('error') or 'segmented capture incomplete or writer failed'
        return meta, sources['status'], sources['camera'], sources['sample']
    return (json.loads((directory / 'capture.json').read_text()),
            *(read_jsonl(directory / name) for name in ('status.jsonl', 'camera.jsonl', 'samples.jsonl')))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture', type=Path)
    p.add_argument('--phases', type=Path)
    args = p.parse_args(argv)
    phases = json.loads(args.phases.read_text()) if args.phases else None
    d = args.capture
    report = analyze(*load_capture(d), phases=phases)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return int(not report['capture_usable'])


if __name__ == '__main__':
    raise SystemExit(main())

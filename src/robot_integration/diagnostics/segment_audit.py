"""Verify segmented diagnostics without loading a capture into memory."""
import argparse
from collections import Counter
import json
from pathlib import Path
from .segmented import iter_rows


def audit(directory):
    directory = Path(directory)
    meta = json.loads((directory / 'manifest.json').read_text())
    previous, counters, init_cutoff = {}, {}, {}
    max_age_ns = meta['metadata'].get('max_age_ns', 300_000_000)
    def update(label, segment, epoch, number, host, *, modulus=None, contiguous=True, invalid='missing'):
        c = counters.setdefault(label, Counter(rows=0, new=0, repeats=0, regressions=0,
            epoch_changes=0, missing_values=0, missing=0, stale=0, uninitialized=0,
            before_reinitialization=0, boundary_comparisons=0,
            boundary_discontinuities=0, max_no_progress_ns=0))
        c['rows'] += 1
        prev = previous.get(label)
        if number is None:
            c[invalid] += 1
        if prev is None:
            if number is not None:
                previous[label] = (segment, epoch, number, host)
            return
        old_segment, old_epoch, old_number, last_progress = prev
        crossing = segment != old_segment
        c['boundary_comparisons'] += crossing
        c['max_no_progress_ns'] = max(c['max_no_progress_ns'], host-last_progress)
        changed = epoch != old_epoch
        delta = (number-old_number) if number is not None else 0
        if modulus is not None:
            delta = (delta+modulus//2) % modulus-modulus//2
        if number is not None:
            if changed:
                c['epoch_changes'] += 1
            elif delta > 0:
                c['new'] += 1
                if contiguous:
                    c['missing_values'] += delta-1
            else:
                c['repeats' if delta == 0 else 'regressions'] += 1
        discontinuity = number is None or changed or delta < 0 or (contiguous and delta > 1)
        c['boundary_discontinuities'] += crossing and discontinuity
        if number is not None and (changed or delta > 0):
            previous[label] = (segment, epoch, number, host)
        else:
            previous[label] = (segment, old_epoch, old_number, last_progress)

    start = meta['metadata']['start_ns']
    end = meta['metadata']['end_ns']
    first = last = None
    observation = Counter(complete=0, non_reused=0, business_valid=0, rejects=0)
    segments = 0
    for segment, source, row in iter_rows(directory):
        segments = segment + 1
        if source == 'status':
            host, epoch = row['receive_ns'], row['generation']
            first = host if first is None else first
            last = host
            update('status', segment, epoch, row['sequence'], host)
            for side in ('left', 'right'):
                arm = row['arms'][side]
                sent = row.get('snapshot_ns')
                arm_stale = arm is not None and sent is not None and sent-arm[1] > max_age_ns
                update('arms.'+side, segment, epoch, None if arm is None or arm_stale else arm[0], host,
                       modulus=1_000_000, invalid='stale' if arm_stale else 'missing')
                stamp = row['grippers'][side]
                raw = row.get('gripper_state', {}).get(side)
                initialized = raw['initialization_state'] == 1 if raw is not None else row['gripper_initialized'][side] is True
                old_epoch, cutoff = init_cutoff.get(side, (epoch, -1))
                barrier = max(cutoff if old_epoch == epoch else -1, row.get('gripper_init_barriers', {}).get(side, -1))
                if stamp is not None and not initialized:
                    barrier = max(barrier, sent if sent is not None else stamp)
                init_cutoff[side] = (epoch, barrier)
                invalid = ('missing' if stamp is None else 'uninitialized' if not initialized else
                           'stale' if sent is not None and sent-stamp > max_age_ns else
                           'before_reinitialization' if stamp <= barrier else None)
                update('grippers.'+side, segment, epoch, stamp if invalid is None else None,
                       host, contiguous=False, invalid=invalid)
        elif source == 'camera':
            update(row['channel'], segment, (row['generation'], row['epoch']), row['number'], row['receive_ns'])
        elif source == 'sample':
            rejection = bool(row.get('reasons'))
            observation['rejects'] += rejection
            if not rejection:
                observation['complete'] += 1
                new = bool(row['timing']) and not any(point['reused'] for point in row['timing'].values())
                observation['non_reused'] += new
                observation['business_valid'] += new and row.get('business_valid') is True
        else:
            raise ValueError(f'unknown source {source}')
    for label, data in counters.items():
        if label in previous:
            data['max_no_progress_ns'] = max(data['max_no_progress_ns'], end-previous[label][3])
    loss_free = (not meta['error'] and not meta['metadata'].get('error') and
                 meta['metadata'].get('completed', True) and
                 not any(n for key in ('dropped', 'failed') for n in meta[key].values()))
    return dict(manifest=meta, segments=segments, channels=counters, observations=observation,
                capture_success=loss_free and meta['metadata'].get('completed') is True,
                evidence_valid=None, acceptance_passed=None,
                elapsed_ns=end-start, status_span_ns=None if first is None else last-first,
                capture_loss_free=loss_free)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    args = parser.parse_args()
    report = audit(args.capture)
    print(json.dumps(report, indent=2))
    raise SystemExit(int(not report['capture_loss_free'] or not report['channels'].get('status')))

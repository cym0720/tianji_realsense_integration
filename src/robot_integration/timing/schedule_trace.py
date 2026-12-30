"""Summarize controller-local D1 flight recorder CSV (one process per file)."""
import argparse
from collections import Counter, defaultdict
import csv
import json

from .measurement import summarize


_PHASES = {
    'owner_cycle', 'passive_poll', 'startup_recovery', 'gripper_tick',
    'telemetry_tick', 'motion_observe', 'control_dispatch', 'control_tick_pre',
    'control_tick_post', 'drag_drain', 'drag_tick', 'drag_wait', 'drag_activate',
    'drag_add_arm', 'drag_exit', 'drag_recover_mode', 'owner_dispatch_return',
    'target_send_attempt', 'request_dequeued', 'dispatch_expired',
    'submit_lock_wait', 'connection_sdk_write', 'drag_sdk_link',
    'drag_activate_entry', 'drag_entry_step', 'drag_recovery_step',
    'command_position_enable', 'command_drag_mode', 'command_drag_enable',
    'drag_sdk_off', 'drag_sdk_idle', 'drag_sdk_repress', 'drag_sdk_release',
    'status_sdk_read', 'status_encode', 'status_write_complete', 'status_write_failed',
}
_DECISIONS = {'reply_accepted', 'reply_completed', 'reply_rejected', 'reply_outcome_unknown'}
_BOUNDARIES = {
    'framed_to_enqueue': ('request_framed', 'request_enqueued'),
    'framed_to_socket': ('request_framed', 'reply_socket_written'),
    'enqueue_to_dequeue': ('request_enqueued', 'request_dequeued'),
    'dequeue_to_decision': ('request_dequeued', 'decision'),
    'decision_to_reply_queue': ('decision', 'reply_queued'),
    'reply_queue_to_socket': ('reply_queued', 'reply_socket_written'),
    'enqueue_to_socket': ('request_enqueued', 'reply_socket_written'),
}

_CORRELATION_EVENTS = _DECISIONS | {
    boundary for pair in _BOUNDARIES.values() for boundary in pair if boundary != 'decision'
}


def summarize_trace(stream):
    """Never infer a missing boundary or treat socket write as network latency."""
    meta = {}
    header = stream.readline()
    while header.startswith('# '):
        key, count = header[2:].strip().split('=', 1)
        meta[key] = int(count)
        header = stream.readline()
    columns = ['event', 'at_us', 'duration_us', 'generation', 'id', 'sequence']
    if header.strip().split(',') != columns:
        raise ValueError('invalid D1 CSV header; expected one recorder dump')

    counts, unpaired = Counter(), Counter()
    durations, requests = defaultdict(list), defaultdict(dict)
    status = Counter(skip_events=0, skipped_periods=0, superseded_frames=0, complete_frames=0,
                     failed_writes=0, complete_without_begin=0)
    snapshots, writes, last_complete = {}, {}, {}
    for row in csv.reader(stream):
        if len(row) != len(columns):
            raise ValueError('invalid D1 CSV row')
        event = row[0]
        at, elapsed, gen, ident, seq = map(int, row[1:])
        if min(at, elapsed, gen, ident, seq) < 0:
            raise ValueError('negative D1 time or identifier')
        counts[event] += 1
        if event in _PHASES:
            durations[event].append(elapsed)
        if event == 'status_periods_skipped':
            status['skip_events'] += 1
            status['skipped_periods'] += ident
        elif event == 'status_overwritten':
            status['superseded_frames'] += ident
        elif event == 'status_snapshot':
            snapshots[(ident, seq)] = at
        elif event == 'status_write_begin':
            writes[(ident, gen, seq)] = at
            snapshot = snapshots.pop((ident, seq), None)
            if snapshot is not None and snapshot <= at:
                durations['status_snapshot_to_write_begin'].append(at - snapshot)
        elif event in ('status_write_complete', 'status_write_failed'):
            begin = writes.pop((ident, gen, seq), None)
            if event == 'status_write_complete':
                status['complete_frames'] += 1
                status['complete_without_begin'] += begin is None
                prev = last_complete.get((ident, gen))
                if prev is not None and prev[0] + 1 == seq and prev[1] <= at:
                    durations['status_write_interval'].append(at - prev[1])
                last_complete[(ident, gen)] = (seq, at)
            else:
                status['failed_writes'] += 1
        # Only correlation boundaries must be unique; timed steps can recur.
        if not ident or event not in _CORRELATION_EVENTS:
            continue
        key = 'decision' if event in _DECISIONS else event
        events = requests[(gen, ident)]
        if key in events:
            raise ValueError(f'duplicate D1 event {key} for generation={gen}, id={ident}')
        events[key] = at

    for events in requests.values():
        if 'request_enqueued' in events:
            if 'request_dequeued' not in events:
                unpaired['enqueued_without_dequeue'] += 1
            if 'reply_socket_written' not in events:
                unpaired['enqueued_without_socket_write'] += 1
        if 'reply_queued' in events and 'reply_socket_written' not in events:
            unpaired['queued_replies_without_socket_write'] += 1
        for metric, (start, end) in _BOUNDARIES.items():
            if start not in events or end not in events:
                continue
            elapsed = events[end] - events[start]
            if elapsed < 0:
                unpaired['negative_' + metric] += 1
            else:
                durations[metric].append(elapsed)
    for event in ('dispatch_expired', 'sdk_queue_expired', 'dispatch_clock_invalid'):
        counts.setdefault(event, 0)
    return {
        'overwritten': meta.get('overwritten', 0),
        'contention_dropped': meta.get('contention_dropped', 0),
        'counts': dict(counts),
        'duration_us': {name: summarize(values) for name, values in durations.items()},
        'unpaired': dict(unpaired),
        'status': dict(status),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace_csv')
    args = parser.parse_args()
    with open(args.trace_csv, encoding='utf-8', newline='') as trace:
        print(json.dumps(summarize_trace(trace), indent=2, sort_keys=True))


if __name__ == '__main__':
    main()

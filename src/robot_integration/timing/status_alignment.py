"""Offline alignment of status socket writes and complete host receives.

Inputs must come from one positively identified capture. A caller explicitly
selects one controller instance/peer and its corresponding host connection.
Do not pair epochs by equal sequence numbers alone across process restarts.
"""
import argparse
import csv
from dataclasses import asdict
import json
import math
from pathlib import Path

from .clock_alignment import AffineClockMap
from .frame_alignment import FrameEvent, compare_frame_epochs
from .measurement import summarize


def read_writes(stream, epoch):
    loss = {}
    for line in stream:
        if not line.startswith('# '):
            break
        name, text = line[2:].strip().split('=', 1)
        if name in loss or not text.isdecimal():
            raise ValueError('invalid trace counter')
        loss[name] = int(text)
    else:
        raise ValueError('missing trace header')
    fields = ('event', 'at_us', 'duration_us', 'generation', 'id', 'sequence')
    if tuple(next(csv.reader((line,)))) != fields:
        raise ValueError('unexpected trace header')
    writes = []
    for row in csv.reader(stream):
        if len(row) != len(fields) or not row[0] or not all(v.isdecimal() for v in row[1:]):
            raise ValueError('invalid trace row')
        event, at, _, generation, instance, sequence = row
        if event == 'status_write_complete' and (int(instance), int(generation)) == epoch:
            writes.append((int(sequence), int(at) * 1_000))
    return writes, loss


def analyze(writes, receives, *, generation, clock, loss) -> dict:
    epoch = ('selected-peer', 0)
    mapping = None
    limits = None
    outside = 0
    outside_ids = set()
    if clock is not None:
        mapping = AffineClockMap(**clock['mapping'])
        limits = (clock['controller_from_ns'], clock['controller_to_ns'], clock['min_rtt_ns'],
                  mapping.controller_origin_ns, mapping.host_origin_ns,
                  mapping.max_fit_residual_ns, mapping.samples_used)
        if (not all(type(v) is int and v >= 0 for v in limits) or limits[0] >= limits[1] or
                not math.isfinite(mapping.host_ns_per_controller_ns) or
                mapping.host_ns_per_controller_ns <= 0 or mapping.samples_used < 3):
            raise ValueError('invalid clock calibration or interval')
    all_remote, remote = [], []
    for sequence, stamp in writes:
        if type(stamp) is not int or stamp < 0:
            raise ValueError('invalid write timestamp')
        event = FrameEvent(epoch, sequence, stamp)
        all_remote.append(event)
        if limits is not None and not limits[0] <= stamp <= limits[1]:
            outside += 1
            outside_ids.add(sequence)
        else:
            remote.append(event)
    host, decode = [], []
    for row in receives:
        if type(row['generation']) is not int or row['generation'] < 1:
            raise ValueError('invalid host generation')
        if row['generation'] != generation:
            continue
        arrive, done = row['receive_ns'], row['decode_ns']
        if type(arrive) is not int or type(done) is not int or not 0 <= arrive <= done:
            raise ValueError('invalid host receive/decode interval')
        host.append(FrameEvent(epoch, row['sequence'], arrive))
        decode.append(done - arrive)
    if not all_remote and not host:
        raise ValueError('no records for selected connection')
    paired = compare_frame_epochs(all_remote, host, {})[epoch]
    if mapping is None:
        result = asdict(paired)
    else:
        # Neither side of an expired or conflicting record can contribute latency.
        excluded = outside_ids | set(paired.conflicting_ids)
        timed = compare_frame_epochs([r for r in remote if r.sequence not in excluded],
                                    [r for r in host if r.sequence not in excluded], {epoch: mapping})
        result = asdict(timed.get(epoch, paired))
        if not result['matched']:
            result['reason'] = 'no_pairs_in_clock_window'
    return dict(alignment=result, decode_duration_ns=summarize(decode) if decode else None,
                sequence_only=dict(paired=paired.unmapped_pairs, controller_only=paired.controller_only,
                                   host_only=paired.host_only, controller_duplicates=paired.controller_duplicates,
                                   host_duplicates=paired.host_duplicates, conflicting_ids=paired.conflicting_ids),
                outside_clock_window=outside, trace_loss=dict(loss),
                trace_complete=all(loss.get(key) == 0 for key in ('overwritten', 'contention_dropped')),
                clock_min_rtt_ns=limits[2] if limits is not None else None,
                clock_max_fit_residual_ns=mapping.max_fit_residual_ns if mapping is not None else None)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('controller_trace', type=Path)
    p.add_argument('host_jsonl', type=Path, help='one generation/sequence/receive_ns/decode_ns record per line')
    p.add_argument('--instance', required=True, type=int)
    p.add_argument('--peer', required=True, type=int)
    p.add_argument('--host-generation', required=True, type=int)
    p.add_argument('--clock-map', type=Path, help='JSON mapping plus calibrated controller_from_ns, controller_to_ns and min_rtt_ns')
    args = p.parse_args(argv)
    with args.controller_trace.open() as f:
        writes, loss = read_writes(f, (args.instance, args.peer))
    clock = json.loads(args.clock_map.read_text()) if args.clock_map else None
    with args.host_jsonl.open() as f:
        summary = analyze(writes, (json.loads(line) for line in f), generation=args.host_generation,
                          clock=clock, loss=loss)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()

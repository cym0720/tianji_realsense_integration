"""Exercise Q1 against the offline C++ ServiceRuntime fixture (loopback only)."""
from dataclasses import asdict
import argparse
import json
from pathlib import Path
import select
import subprocess

from robot_integration.diagnostics.status_capture import main as capture
from robot_integration.timing.clock_alignment import AffineClockMap
from robot_integration.timing.schedule_trace import summarize_trace
from robot_integration.timing.status_alignment import analyze, read_writes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixture', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    trace_path = args.output / 'runtime.csv'
    host_path = args.output / 'host.jsonl'
    with trace_path.open('x') as trace, (args.output / 'fixture.log').open('x') as log:
        with subprocess.Popen([str(args.fixture.resolve()), '--runtime-probe'], stdout=subprocess.PIPE,
                              stderr=log, text=True) as child:
            try:
                if child.stdout is None or not select.select([child.stdout], [], [], 3)[0]:
                    raise RuntimeError('fixture did not publish loopback port')
                ready, port = child.stdout.readline().split()
                if ready != 'READY':
                    raise RuntimeError('invalid fixture readiness')
                rc = capture(['--port', port, '--duration', '8.4', '--output', str(host_path)])
                remainder, _ = child.communicate(timeout=3)
                trace.write(remainder)
                if child.returncode or rc:
                    raise RuntimeError('fixture or capture did not complete successfully')
            finally:
                if child.poll() is None:
                    child.kill()
    with trace_path.open() as stream:
        schedule = summarize_trace(stream)
    with trace_path.open() as stream:
        peers = {tuple(map(int, (cols[4], cols[3], cols[5]))) for line in stream
                 if (cols := line.strip().split(','))[0] == 'status_peer_accepted'}
    if len(peers) != 1:
        raise RuntimeError(f'expected one positively identified peer, got {peers}')
    instance, peer, sequence_at_accept = peers.pop()
    with trace_path.open() as stream:
        writes, loss = read_writes(stream, (instance, peer))
    rows = [json.loads(line) for line in host_path.read_text().splitlines()]
    if {r['generation'] for r in rows} != {1}:
        raise RuntimeError('unexpected reconnect in fixture')
    # Linux C++ steady_clock and Python monotonic share CLOCK_MONOTONIC here.
    # This identity is local to this fixture; it is not cross-host calibration.
    clock = dict(mapping=asdict(AffineClockMap(0, 0, 1.0, 0, 3)),
                 controller_from_ns=0, controller_to_ns=2**63-1, min_rtt_ns=0)
    q1 = analyze(writes, rows, generation=1, clock=clock, loss=loss)
    def devices(group, side):
        samples = [row[group][side] for row in rows]
        return dict(valid=sum(v is not None for v in samples), missing=samples.count(None),
                    distinct_observed=len({tuple(v) if isinstance(v, list) else v
                                           for v in samples if v is not None}))
    device = {f'{group}.{side}': devices(group, side)
              for group in ('arms', 'grippers') for side in ('left', 'right')}
    last_attempt = max((seq for seq, _ in writes), default=sequence_at_accept)
    status = schedule['status']
    cap = json.loads(host_path.with_suffix('.jsonl.meta.json').read_text())
    accounting = dict(snapshots_generated=schedule['counts']['status_snapshot'],
        sequence_at_accept=sequence_at_accept, complete_writes=len(writes), complete_receives=len(rows),
        skip_events=status['skip_events'], skipped_periods=status['skipped_periods'],
        failed_writes=status['failed_writes'], replaced_frames=status['superseded_frames'],
        trace_overwritten=loss['overwritten'], trace_contention_dropped=loss['contention_dropped'],
        host_record_dropped=cap['capacity_dropped'])
    report = dict(accounting=accounting, schedule=schedule, q1=q1, devices=device, complete_decoded=len(rows),
                  sequence_at_accept=sequence_at_accept,
                  snapshots_after_last_complete=schedule['counts']['status_snapshot'] - last_attempt,
                  clock_source='local CLOCK_MONOTONIC only')
    (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    assert status['skipped_periods'] >= status['skip_events'] >= 1  # injected stall, no catch-up
    assert schedule['status']['complete_frames'] == len(writes)
    assert device['arms.right']['missing'] > device['arms.left']['missing']
    assert device['arms.right']['distinct_observed'] < device['arms.left']['distinct_observed']
    assert min(device['grippers.' + side]['distinct_observed'] for side in ('left', 'right')) > 5
    if q1['trace_complete']:
        assert q1['sequence_only']['paired'] == len(writes) == len(rows)
        assert last_attempt - sequence_at_accept == len(writes) + schedule['status']['superseded_frames']
        assert schedule['status']['complete_without_begin'] == 0
        assert schedule['status']['failed_writes'] == 0
    print(json.dumps(dict(q1=q1, counts=schedule['status'], devices=device), indent=2))


if __name__ == '__main__':
    main()

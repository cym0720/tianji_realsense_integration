"""Wall-clock offline recorder soak; no sockets, SDK or camera devices."""
import argparse
import json
from pathlib import Path
import resource
import time

from robot_integration.diagnostics.segment_audit import audit
from robot_integration.diagnostics.segmented import SegmentedRecorder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--seconds', type=int, default=1800)
    parser.add_argument('--segment-rows', type=int, default=30_000)
    parser.add_argument('--capacity', type=int, default=4096)
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error('--seconds must be positive')
    recorder = SegmentedRecorder(args.output, capacity=args.capacity, segment_rows=args.segment_rows)
    start = time.monotonic_ns()
    completed = False
    try:
        for i in range(args.seconds*500+1):
            deadline = start+2_000_000*i
            remaining = (deadline-time.monotonic_ns())/1e9
            if remaining > 0:
                time.sleep(remaining)
            t = time.monotonic_ns()
            n = i%1_000_000
            recorder.record('status', dict(generation=1, sequence=i, receive_ns=t, decode_ns=t, snapshot_ns=t,
                arms=dict(left=[n,t], right=[n,t]), grippers=dict(left=t,right=t),
                gripper_initialized=dict(left=True,right=True)))
            if i%17 == 0:
                for ch in ('head', 'left', 'right'):
                    recorder.record('camera', dict(channel='camera.'+ch+'.color', receive_ns=t,
                                                 generation=1, epoch=0, number=i//17))
        completed = True
    finally:
        end = time.monotonic_ns()
        recorder.close(metadata=dict(start_ns=start, end_ns=end, target_hz=500, simulated=True,
                                     completed=completed, max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss))
    report = audit(args.output)
    print(json.dumps(report, indent=2))
    return int(not report['capture_loss_free'] or report['elapsed_ns'] < args.seconds*1_000_000_000 or any(
        c['boundary_discontinuities'] or c['missing_values'] or c['regressions'] for c in report['channels'].values()))


if __name__ == '__main__':
    raise SystemExit(main())

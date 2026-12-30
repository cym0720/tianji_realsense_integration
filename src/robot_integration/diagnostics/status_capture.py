"""Collect bounded per-frame evidence from the actual read-only status client."""
import argparse
import json
import math
from pathlib import Path
import time

from robot_integration.controller_client.client import ControllerClient


class StatusCapture:
    def __init__(self, capacity):
        if type(capacity) is not int or not 1 <= capacity <= 500_000:
            raise ValueError('capacity must be in 1..500000')
        self.capacity = capacity
        self.rows = []
        self.dropped = 0

    def record(self, snapshot, decode_ns):
        # Single writer (ControllerClient); no locks, I/O or history polling.
        if len(self.rows) == self.capacity:
            self.dropped += 1
            return
        self.rows.append((snapshot, decode_ns))

    def dump(self, path):
        # Call only after closing/joining the client. No rewriting existing evidence.
        with path.open('x', encoding='utf-8') as out:
            for snap, decode_ns in self.rows:
                arms = {side: [arm.frame_serial, arm.controller_receive_ns] if arm else None
                        for side, arm in snap.arms.items()}
                grippers = {side: grip.controller_receive_ns if grip else None
                            for side, grip in snap.grippers.items()}
                initialized = {side: grip.initialization_state == 1 if grip else None
                               for side, grip in snap.grippers.items()}
                print(json.dumps(dict(generation=snap.connection_generation, sequence=snap.sequence,
                                      receive_ns=snap.host_receive_ns, decode_ns=decode_ns,
                                      snapshot_ns=snap.controller_send_ns,
                                      arms=arms, grippers=grippers, gripper_initialized=initialized)), file=out)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--duration', type=float, required=True, help='capture seconds')
    parser.add_argument('--capacity', type=int, default=65536)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or not 0 < args.duration <= 3600:
        parser.error('duration must be in (0, 3600]')
    meta = args.output.with_suffix(args.output.suffix + '.meta.json')
    if args.output.exists() or meta.exists():
        parser.error('output already exists')
    capture = StatusCapture(args.capacity)
    start = time.monotonic_ns()
    with ControllerClient(args.host, args.port, on_status_frame=capture.record):
        time.sleep(args.duration)
    end = time.monotonic_ns()
    capture.dump(args.output)
    summary = dict(start_ns=start, end_ns=end, host=args.host, port=args.port,
                   kept=len(capture.rows), capacity_dropped=capture.dropped,
                   generations=sorted({row[0].connection_generation for row in capture.rows}))
    with meta.open('x', encoding='utf-8') as out:
        print(json.dumps(summary, indent=2), file=out)
    print(json.dumps(summary))
    return 0 if capture.rows and not capture.dropped else 1


if __name__ == '__main__':
    raise SystemExit(main())

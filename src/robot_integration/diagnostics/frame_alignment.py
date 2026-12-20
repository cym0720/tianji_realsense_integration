"""Summarize the read-only frame timing probe output."""
from dataclasses import asdict
import json
from pathlib import Path
from robot_integration.timing.clock_alignment import AffineClockMap
from robot_integration.timing.frame_alignment import compare_frame_times


def main():
    base = Path('outputs/gripper_tests')
    with (base / 'clock_before_frame_probe.json').open() as f:
        clock = json.load(f)
    mapping = AffineClockMap(clock['controller_origin_ns'], clock['host_origin_ns'],
                             clock['host_ns_per_controller_ns'],
                             round(clock['max_fit_residual_ms'] * 1e6), clock['fit_samples'])
    def frames(path):
        with path.open() as f:
            return [tuple(map(int, line.split())) for line in f]
    result = compare_frame_times(frames(base / 'controller_frame_times.txt'),
                                 frames(base / 'host_frame_times.txt'), mapping)
    print(json.dumps(asdict(result), indent=2))


if __name__ == '__main__':
    main()

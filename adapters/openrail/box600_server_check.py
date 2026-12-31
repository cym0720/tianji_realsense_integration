"""Record the real Box600 predictor wire output on the packaged F5 frame.

No RobotProxy, robot connection, or control path. This is a server diagnostic,
not live inference. The side-by-side reset reference is not an executable target.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np

from .pi05_box600 import finite, load_reset, read_exact


def record(model, python, output, reset):
    with np.load(model/'offline/F5_002.npz', allow_pickle=False) as data:
        state = finite(data['state'], (16,)).astype('<f4')
        rgb = data['rgb']
        if rgb.dtype != np.uint8 or rgb.shape != (3, 360, 640, 3):
            raise ValueError('unexpected packaged reference RGB format')
        seed = int(data['seed'].item())
        expected = finite(data['expected'], (50, 16))
    reset_reference = load_reset(reset)
    output.mkdir(mode=0o700, exist_ok=False)
    env = {k: v for k, v in os.environ.items() if k not in (
        'PYTHONPATH', 'VIRTUAL_ENV', 'FIELD_SSH_PASSWORD', 'SSHPASS', 'SSH_ASKPASS')}
    cmd = ['bash', '-c', 'source "$1/setup.sh" && exec "$2" -Bu "$1/eval30_val60_gpu7/predict.py"',
           'predictor', str(model.resolve()), str(python.absolute())]
    with (output/'server.stderr.log').open('wb') as log:
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=log, env=env) as server:
            try:
                assert server.stdin is not None and server.stdout is not None
                if read_exact(server.stdout, 6, 240) != b'READY\n':
                    raise RuntimeError('unexpected predictor handshake')
                start = time.monotonic()
                server.stdin.write(f'F5 {seed}\n'.encode() + state.tobytes() + rgb.tobytes())
                server.stdin.flush()
                payload = read_exact(server.stdout, 3200, 180)
                elapsed = time.monotonic() - start
            finally:
                server.terminate()
                try:
                    server.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait()
    (output/'response.bin').write_bytes(payload)
    actions = np.frombuffer(payload, dtype='<f4').reshape(50, 16)
    np.savez_compressed(output/'exchange.npz', state=state, rgb=rgb, seed=seed,
                        actions=actions, expected=expected)
    error = np.abs(finite(actions, (50, 16)) - expected)
    report = dict(input_source='packaged F5 recorded frame; not robot telemetry',
                  shape=list(actions.shape), seed=seed, request_seconds=elapsed,
                  joint_error_max_rad=float(error[:, :14].max()),
                  gripper_error_max_m=float(error[:, 14:].max()),
                  reset_reference_only=reset_reference, reset_executed=False, robot_connected=False)
    (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('model-dir', 'model-python', 'output', 'reset-trajectory'):
        parser.add_argument('--'+name, type=Path, required=True)
    a = parser.parse_args()
    print(json.dumps(record(a.model_dir, a.model_python, a.output, a.reset_trajectory)))


if __name__ == '__main__':
    main()

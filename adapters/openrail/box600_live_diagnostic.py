"""One formal OpenRAIL RobotProxy → packaged Box600 Server → evidence only."""
import argparse
from contextlib import closing
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np

from .pi05_box600 import ROLES, finite, read_exact

LABEL = '仅诊断，不可执行 / DIAGNOSTIC ONLY — NOT EXECUTABLE'
TIMING = {'arm.left', 'arm.right', 'gripper.left', 'gripper.right',
          *('camera.' + role for role in ROLES)}


def diagnostic_input(obs, cfg):
    for key in ('joints', 'left', 'right', 'camera'):
        if not isinstance(cfg[key]['reason'], str) or not cfg[key]['reason'].strip():
            raise ValueError(f'{key}: explicit diagnostic rationale required')
    if cfg['joints']['mode'] != 'controller_rad_passthrough_unverified':
        raise ValueError('explicit joint passthrough assumption required')
    if cfg['camera']['mode'] != 'native_640x360_unverified_f5_geometry':
        raise ValueError('explicit unverified camera geometry required')
    grips = finite([cfg[s]['constant_m'] for s in ('left', 'right')], (2,))
    if np.any(grips < 0):
        raise ValueError('negative diagnostic opening')
    raw = np.asarray(obs['obs.state'])
    state = finite(raw, (16,))
    evidence = obs['readonly_evidence']
    stamps = evidence['timing']
    if set(stamps) != TIMING or any(item['reused'] for item in stamps.values()):
        raise ValueError('missing or reused synchronized source')
    images = []
    for role in ROLES:
        spec = evidence['active_profiles'][role]['color']
        image = np.asarray(obs['cam.' + role])
        if ((spec['width'], spec['height'], spec['fps'], spec['format'].split('.')[-1])
                != (640, 360, 30, 'rgb8') or image.shape != (360, 640, 3) or image.dtype != np.uint8):
            raise ValueError(f'unexpected native RGB: {role}')
        images.append(image)
    return raw, np.asarray([*state[:14], *grips], dtype='<f4'), np.stack(images)


def exchange(proxy, server, cfg, out, count, timeout=180):
    previous = 0
    for i in range(count):
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            obs = proxy.retrieve_observation()
            if obs is not None:
                stamp = obs['ref_timestamp']
                if type(stamp) in (int, np.int64, np.uint64) and stamp > previous and 0 <= time.monotonic_ns()-stamp <= 500_000_000:
                    break
            time.sleep(.005)
        else:
            raise TimeoutError('no fresh advancing OpenRAIL observation')
        previous = int(stamp)
        raw, state, rgb = diagnostic_input(obs, cfg)
        seed = 200002000 + i
        base = f'{i:03d}-{previous}'
        np.savez_compressed(out/(base+'.input.npz'), ref_timestamp_ns=previous, seed=seed,
                            state=state, rgb=rgb, openrail_state=raw,
                            openrail_velocity=finite(obs['obs.velocity'], (14,)))
        t = time.perf_counter_ns()
        server.stdin.write(f'F5 {seed}\n'.encode() + state.tobytes() + rgb.tobytes())
        server.stdin.flush()
        payload = read_exact(server.stdout, 3200, timeout)
        elapsed = (time.perf_counter_ns()-t)*1e-6
        (out/(base+'.response.bin')).write_bytes(payload)
        actions = np.frombuffer(payload, dtype='<f4').reshape(50, 16)
        finite(actions, (50, 16))
        np.savez_compressed(out/(base+'.output.npz'), ref_timestamp_ns=previous, model_output=actions)
        rec = dict(label=LABEL, executable=False, ref_timestamp_ns=previous, file_prefix=base,
                   seed=seed, shape=[50, 16], request_ms=elapsed, observation=obs['readonly_evidence'],
                   input_assumptions=cfg)
        with (out/'records.jsonl').open('a', encoding='utf-8') as stream:
            print(json.dumps(rec, ensure_ascii=False, allow_nan=False), file=stream)
        print(json.dumps({k: rec[k] for k in ('label', 'file_prefix', 'shape', 'request_ms')}, ensure_ascii=False), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('model-dir', 'model-python', 'camera-config', 'assumptions', 'output'):
        p.add_argument('--'+name, type=Path, required=True)
    p.add_argument('--count', type=int, default=1)
    p.add_argument('--confirm-exclusive-devices', action='store_true')
    a = p.parse_args()
    if not a.confirm_exclusive_devices or not 1 <= a.count <= 10:
        p.error('verify and lock exclusive camera/5761 ownership; count must be 1–10')
    from client.robots.robot_proxy import RobotProxy
    from conf.robots_conf import get_tianji_config
    assumptions = json.loads(a.assumptions.read_text())
    cfg = get_tianji_config()
    cfg.observation_mode, cfg.enable_motion = 'whole_body', False
    cfg.camera_config, cfg.include_readonly_evidence = str(a.camera_config.resolve()), True
    a.output.mkdir(mode=0o700, exist_ok=False)
    env = {k: v for k, v in os.environ.items() if k not in (
        'PYTHONPATH', 'VIRTUAL_ENV', 'FIELD_SSH_PASSWORD', 'SSHPASS', 'SSH_ASKPASS')}
    cmd = ['bash', '-c', 'source "$1/setup.sh" && exec "$2" -Bu "$1/eval30_val60_gpu7/predict.py"',
           'predictor', str(a.model_dir.resolve()), str(a.model_python.absolute())]
    with (a.output/'server.stderr.log').open('wb') as log, subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, env=env) as server:
        try:
            if read_exact(server.stdout, 6, 240) != b'READY\n':
                raise RuntimeError('unexpected Box600 Server handshake')
            with closing(RobotProxy('tianji', cfg, startup_timeout=60)) as proxy:
                exchange(proxy, server, assumptions, a.output, a.count)
        finally:
            server.terminate()
            try:
                server.wait(timeout=10)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait()


if __name__ == '__main__':
    main()

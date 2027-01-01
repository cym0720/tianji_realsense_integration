"""Shared Box600 wire format and calibration; the standalone CLI is read-only.

No reset, joint, or gripper command is exposed by this module.
"""
import argparse
from contextlib import closing
import hashlib
import json
from numbers import Integral
import os
from pathlib import Path
import select
import subprocess
import time

import numpy as np

ROLES = ('head', 'hand_left', 'hand_right')
TIMING = {'arm.left', 'arm.right', 'gripper.left', 'gripper.right',
          *('camera.' + role for role in ROLES)}


def finite(x, shape):
    x = np.asarray(x)
    if x.shape != shape or x.dtype.kind not in 'fiu' or not np.isfinite(x).all():
        raise ValueError(f'expected finite numeric array {shape}')
    return x.astype(float)


def load_contract(document):
    def source(section, label):
        if not isinstance(section.get('source'), str) or not section['source'].strip():
            raise ValueError(f'{label} requires a verified source')
    c = document.get('camera', {})
    source(c, 'camera')
    mode = c.get('mode')
    if mode == 'crop':
        if type(c.get('top')) is not int or not 0 <= c['top'] <= 120:
            raise ValueError('camera crop must specify a verified top row')
    elif mode == 'resize':
        if c.get('interpolation') not in ('area', 'linear', 'nearest', 'cubic', 'lanczos4'):
            raise ValueError('camera resize must specify the original interpolation')
    elif mode != 'native_640x360':
        raise ValueError('camera preprocessing not established')
    j = document.get('joints', {})
    source(j, 'joints')
    order = j.get('source_order', list(range(14)))
    if len(order) != 14 or any(type(i) is not int for i in order) or sorted(order) != list(range(14)):
        raise ValueError('invalid controller-to-training joint permutation')
    signs = finite(j.get('signs'), (14,))
    zeros = finite(j.get('zeros_rad'), (14,))
    limits = finite(j.get('limits_rad'), (14,2))
    jumps = finite(j.get('jump_rad'), (14,))
    if not np.all(np.abs(signs) == 1) or np.any(limits[:,0] >= limits[:,1]) or np.any(jumps <= 0):
        raise ValueError('invalid joint mapping, limits or jump diagnostics')
    grips = document.get('grippers', {})
    if set(grips) != {'left', 'right'}:
        raise ValueError('left and right gripper physical calibration required')
    curves = []
    for side in ('left', 'right'):
        g = grips[side]
        source(g, f'{side} gripper')
        n = len(g.get('raw', ()))
        raw, meters = finite(g.get('raw'), (n,)), finite(g.get('meters'), (n,))
        if (n < 2 or np.any(np.diff(raw) <= 0) or np.any(raw < 0) or np.any(raw > 1000)
                or np.any(raw != np.rint(raw)) or np.any(meters < 0)
                or not (np.all(np.diff(meters) > 0) or np.all(np.diff(meters) < 0))):
            raise ValueError(f'invalid {side} gripper measured curve')
        curves.append((raw, meters))
    return c, np.array(order), signs, zeros, limits, jumps, curves


def make_input(observation, contract):
    c, order, signs, zeros, _, _, curves = contract
    state = finite(observation['obs.state'], (16,))
    # Proxy publishes raw controller integer / 1000, represented in float32.
    r = state[14:] * 1000
    if np.any(np.abs(r - np.rint(r)) > 1e-3):
        raise ValueError('unexpected gripper feedback representation')
    opening = []
    for tick, (raw, meters) in zip(np.rint(r), curves, strict=True):
        if not raw[0] <= tick <= raw[-1]:
            raise ValueError('gripper feedback outside calibrated range')
        opening.append(np.interp(tick, raw, meters))
    views = []
    for role in ROLES:
        x = np.asarray(observation['cam.'+role])
        mode = c['mode']
        expected = (360,640,3) if mode == 'native_640x360' else (480,640,3)
        if x.shape != expected or x.dtype != np.uint8:
            raise ValueError(f'{role}: expected RGB uint8 {expected}')
        if mode == 'crop':
            x = x[c['top']:c['top']+360]
        elif mode == 'resize':
            import cv2
            x = cv2.resize(x, (640,360), interpolation=getattr(cv2, 'INTER_'+c['interpolation'].upper()))
        views.append(x)
    return np.array([*(state[order]*signs+zeros), *opening], dtype='<f4'), np.stack(views)


def decode(actions, model_state, contract):
    _, order, signs, zeros, limits, jumps, curves = contract
    a = finite(actions, (50,16))
    model_state = finite(model_state, (16,))
    q = np.empty((50,14)); q[:,order] = (a[:,:14]-zeros)*signs
    current = np.empty(14); current[order] = (model_state[:14]-zeros)*signs
    diffs = np.diff(np.vstack((current,q)), axis=0)
    ticks = np.full((50,2), np.nan)
    for i,(raw, meters) in enumerate(curves):
        ix = np.argsort(meters)
        opening = a[:,14+i].astype(np.float64, copy=True)
        # Accept only the adjacent float32 wire value, not a general epsilon
        # interval. In particular, never clip arbitrary physical overtravel.
        for end, direction in ((meters[ix[0]], -1), (meters[ix[-1]], 1)):
            wire = np.float32(end)
            adjacent = np.nextafter(wire, np.float32(direction*np.inf))
            outside = direction*(opening-end) > 0
            rounded = (opening == float(wire)) | (opening == float(adjacent))
            opening[outside & rounded] = end
        ticks[:,i] = np.rint(np.interp(opening, meters[ix], raw[ix], left=np.nan, right=np.nan))
    return np.column_stack((q,ticks)), {
        'first_delta_rad': diffs[0].tolist(),
        'chunk_max_delta_rad': np.abs(diffs[1:]).max(axis=0).tolist(),
        'joint_limit_violations': np.argwhere((q < limits[:,0]) | (q > limits[:,1])).tolist(),
        # Historical diagnostic threshold only. Not a servo step or admission limit.
        'joint_jump_flags': np.argwhere(np.abs(diffs) > jumps).tolist(),
        'gripper_min_m': a[:,14:].min(axis=0).tolist(), 'gripper_max_m': a[:,14:].max(axis=0).tolist(),
        'gripper_uncalibrated_targets': np.argwhere(~np.isfinite(ticks)).tolist(),
    }


def load_reset(path):
    from robot_integration.body.tianji.trajectory import load_manual_trajectory
    t = load_manual_trajectory(path)
    return dict(source=str(path.resolve()), sha256=hashlib.sha256((path/'trajectory.npz').read_bytes()).hexdigest(),
                field='ctrl[0,:14]', joints_rad=t.positions_rad[0].reshape(14).tolist())


def read_exact(stream, n, timeout):
    data = bytearray()
    until = time.monotonic() + timeout
    while len(data) < n:
        left = until - time.monotonic()
        if left <= 0 or not select.select([stream], [], [], left)[0]:
            raise TimeoutError('packaged predictor timed out')
        b = os.read(stream.fileno(), n-len(data))
        if not b:
            raise EOFError('packaged predictor exited')
        data.extend(b)
    return bytes(data)


def run(proxy, predictor, contract, out, count, first_seed, timeout):
    stamp = 0
    for i in range(count):
        until = time.monotonic()+timeout
        while True:
            obs = proxy.retrieve_observation()
            if obs is not None:
                break
            if time.monotonic() >= until:
                raise TimeoutError('no real whole-body observation')
            time.sleep(.005)
        new_stamp = obs['ref_timestamp']
        if not isinstance(new_stamp, Integral) or isinstance(new_stamp, bool) or new_stamp <= stamp:
            raise ValueError('reference timestamp did not advance')
        stamp = int(new_stamp)
        age_ns = time.monotonic_ns() - stamp
        if not 0 <= age_ns <= 500_000_000:
            raise ValueError('whole-body observation outside 500 ms diagnostic freshness window')
        evidence = obs.get('readonly_evidence')
        if not evidence or not evidence['timing'] or any(x['reused'] for x in evidence['timing'].values()):
            raise ValueError('missing or reused observation evidence')
        if contract[0]['mode'] == 'native_640x360':
            for role in ROLES:
                spec = evidence['active_profiles'][role]['color']
                if (spec['width'], spec['height'], spec['fps'], spec['format'].split('.')[-1]) != (640, 360, 30, 'rgb8'):
                    raise ValueError(f'unexpected native profile: {role}')
        state, rgb = make_input(obs, contract)
        velocity = finite(obs['obs.velocity'], (14,))
        seed = first_seed+i
        name = out / f'{i:04d}-{stamp}'
        np.savez_compressed(str(name)+'.input.npz', ref_timestamp_ns=stamp, seed=seed, face='F5',
                            state=state, rgb=rgb, openrail_state=obs['obs.state'], openrail_velocity=velocity)
        t = time.perf_counter_ns()
        predictor.stdin.write(f'F5 {seed}\n'.encode()+state.tobytes()+rgb.tobytes()); predictor.stdin.flush()
        raw_bytes = read_exact(predictor.stdout, 3200, timeout)
        latency = (time.perf_counter_ns()-t)*1e-6
        raw = np.frombuffer(raw_bytes, dtype='<f4').reshape(50,16)
        decoded, report = decode(raw, state, contract)
        np.savez_compressed(str(name)+'.output.npz', ref_timestamp_ns=stamp, model_output=raw, targets=decoded)
        with (out/'records.jsonl').open('a', encoding='utf-8') as f:
            row = dict(ref_timestamp_ns=stamp, file_prefix=name.name, model_request_ms=latency,
                       observation=evidence, **report)
            print(json.dumps(row), file=f)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for key in ('model-dir','model-python','camera-config','mapping','reset-trajectory','output'):
        p.add_argument('--'+key, type=Path, required=True)
    p.add_argument('--count', type=int, default=3)
    p.add_argument('--seed', type=int, default=200002000)
    p.add_argument('--confirm-exclusive-devices', action='store_true')
    args = p.parse_args()
    if not args.confirm_exclusive_devices or not 1 <= args.count <= 100 or args.seed < 0:
        p.error('verify exclusive 5761/cameras and select 1–100 observations and a nonnegative seed')
    contract_source = json.loads(args.mapping.read_text())
    contract = load_contract(contract_source)
    reset = load_reset(args.reset_trajectory)
    root = args.model_dir.resolve()
    args.output.mkdir(mode=0o700, exist_ok=False)
    (args.output/'metadata.json').write_text(json.dumps(dict(model='pi05_box600_B@30000', face='F5',
        manifest_sha256=hashlib.sha256((root/'SHA256SUMS').read_bytes()).hexdigest(), mapping=contract_source,
        reset_reference_only=reset, motion_enabled=False, roles=ROLES), ensure_ascii=False, indent=2))
    env = os.environ.copy()
    for key in ('PYTHONPATH','VIRTUAL_ENV','FIELD_SSH_PASSWORD','SSHPASS','SSH_ASKPASS'):
        env.pop(key, None)
    cmd = ['bash','-c','source "$1/setup.sh" && exec "$2" -Bu "$1/eval30_val60_gpu7/predict.py"',
           'predictor',str(root),str(args.model_python.absolute())]
    from client.robots.robot_proxy import RobotProxy
    from conf.robots_conf import get_tianji_config
    cfg = get_tianji_config()
    cfg.observation_mode = 'whole_body'; cfg.enable_motion = False
    cfg.camera_config = str(args.camera_config.resolve())
    cfg.include_readonly_evidence = True
    with (args.output/'predictor.stderr.log').open('wb') as log:
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, env=env) as predictor:
            try:
                if read_exact(predictor.stdout, 6, 240) != b'READY\n':
                    raise RuntimeError('unexpected predictor handshake')
                with closing(RobotProxy('tianji', cfg, startup_timeout=60)) as proxy:
                    run(proxy, predictor, contract, args.output, args.count, args.seed, 180)
            finally:
                predictor.terminate()
                try:
                    predictor.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    predictor.kill()
                    predictor.wait()
    print(f'only read / no action execution: {args.output}')


if __name__ == '__main__':
    main()

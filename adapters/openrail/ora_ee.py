"""One formal OpenRAIL ORA inference followed only by middleware pose solve.

Use the official, pickle-based OpenRAIL ZMQ transport only for a trusted server.
No inferred values are passed into the joint trajectory/controller pipeline.
"""
import argparse
from contextlib import ExitStack, closing
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from robot_integration.body.tianji.ee_pose import EEPose


def _vector(value, n):
    a = np.asarray(value)
    if a.shape != (n,) or a.dtype.kind not in 'fiu' or not np.isfinite(a).all():
        raise ValueError(f'expected {n} finite numeric values')
    return a.astype(float)


def validate_config(cfg):
    if not isinstance(cfg['model_id'], str) or not cfg['model_id'].strip():
        raise ValueError('model_id must identify the intended checkpoint')
    width, horizon, index = (cfg[k] for k in ('width', 'horizon', 'step_index'))
    if any(type(v) is not int for v in (width, horizon, index)) or not (1 <= width <= 256 and 0 <= index < horizon <= 128):
        raise ValueError('invalid action chunk dimensions or selected step')
    if cfg['position_unit'] not in ('m', 'mm'):
        raise ValueError('unsupported position unit')
    mode = cfg['mode']
    if mode not in ('absolute', 'delta_observation', 'delta_cumulative'):
        raise ValueError('unsupported action semantics')
    if mode == 'absolute' and cfg['delta_axes'] is not None or mode != 'absolute' and cfg['delta_axes'] not in ('reference', 'tcp'):
        raise ValueError('explicit delta axes required for delta actions only')
    if cfg['rotation'] not in ('quaternion_xyzw', 'rotvec_rad'):
        raise ValueError('unsupported rotation representation')
    _vector(cfg['offset'], width)
    if np.any(_vector(cfg['scale'], width) <= 0):
        raise ValueError('normalization scale must be positive')
    if not cfg['arms'] or set(cfg['arms']) - {'left', 'right'}:
        raise ValueError('configure one or both named arms')
    used = set()
    n = 7 if cfg['rotation'] == 'quaternion_xyzw' else 6
    for arm in cfg['arms'].values():
        indices = arm['indices']
        if (len(indices) != n or any(type(i) is not int or not 0 <= i < width for i in indices)
                or len(set(indices)) != n or used.intersection(indices)):
            raise ValueError('invalid or overlapping Cartesian indices')
        if any(not isinstance(arm[k], str) or not arm[k] for k in ('frame', 'tcp')):
            raise ValueError('reference and TCP names are required')
        used.update(indices)
    ignored = cfg['ignored_indices']
    if any(type(i) is not int for i in ignored) or len(set(ignored)) != len(ignored) or used.intersection(ignored) or used.union(ignored) != set(range(width)):
        raise ValueError('all non-pose channels (including gripper) must be explicitly ignored')


def decode_targets(chunk, cfg, anchors=None):
    """Denormalize the selected horizon step; cumulative mode composes the prefix."""
    validate_config(cfg)
    raw = np.asarray(chunk)
    width, step = cfg['width'], cfg['step_index']
    if raw.shape != (cfg['horizon'], width):
        raise ValueError('response action chunk shape differs from model contract')
    points = np.stack([_vector(row, width) for row in raw]) * cfg['scale'] + cfg['offset']
    goals = {}
    for side, spec in cfg['arms'].items():
        mode = cfg['mode']
        rows = points[:step+1] if mode == 'delta_cumulative' else points[step:step+1]
        p, r = np.zeros(3), Rotation.identity()
        if mode != 'absolute':
            if anchors is None:
                raise ValueError('delta requires same-observation TCP anchors')
            frame = anchors[side]
            p, r = frame[:3, 3].copy(), Rotation.from_matrix(frame[:3, :3])
        for x in rows[:, spec['indices']]:
            dp = x[:3] * (.001 if cfg['position_unit'] == 'mm' else 1.)
            if cfg['rotation'] == 'quaternion_xyzw':
                if abs(np.linalg.norm(x[3:]) - 1) > 1e-4:
                    raise ValueError('model quaternion is not unit length')
                dr = Rotation.from_quat(x[3:])
            else:
                dr = Rotation.from_rotvec(x[3:])
            if mode == 'absolute':
                p, r = dp, dr
            elif cfg['delta_axes'] == 'tcp':
                p, r = p + r.apply(dp), r * dr
            else:
                p, r = p + dp, dr * r
        goals[side] = EEPose(spec['frame'], spec['tcp'], tuple(p.tolist()), tuple(r.as_quat().tolist()))
    return goals


def exchange_once(proxy, transport, cfg, instruction, output, *, timeout_s):
    import cv2
    validate_config(cfg)
    deadline = time.monotonic() + timeout_s
    while (obs := proxy.retrieve_observation()) is None:
        if time.monotonic() >= deadline:
            raise TimeoutError('no synchronized whole-body observation')
        time.sleep(.005)
    stamp = int(obs['ref_timestamp'])
    state = _vector(obs['obs.state'], 16)
    velocity = _vector(obs['obs.velocity'], 14)
    images = {}
    for role in ('head', 'hand_left', 'hand_right'):
        key = 'cam.' + role
        image = obs[key]
        if image.shape != (480, 640, 3) or image.dtype != np.uint8:
            raise ValueError(f'{key}: expected real uint8 640x480 RGB')
        ok, jpg = cv2.imencode('.jpg', image[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok:
            raise RuntimeError(f'{key}: JPEG encoding failed')
        images[key] = jpg.tobytes()
    if not instruction.strip():
        raise ValueError('a nonempty ORA instruction is required')
    request_id = uuid.uuid4().hex
    payload = dict(type='vla_obs', ref_timestamp=stamp, loc_timestamp=time.perf_counter(),
                   obs=dict(images, state=np.asarray(obs['obs.state']), language=[instruction]))
    evidence = dict(request_id=request_id, ref_timestamp_ns=stamp, model_action_config=cfg,
                    observation=dict(state=state.tolist(), velocity=velocity.tolist(), instruction=instruction,
                                     jpeg_sha256={k: hashlib.sha256(v).hexdigest() for k, v in images.items()}),
                    motion_requested=False)
    try:
        if not transport.sendMessage(payload, meta={'request_id': request_id}):
            raise TimeoutError('ORA request was not sent')
        deadline = time.monotonic() + timeout_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('no matching ORA response')
            reply = transport.recvMessage(timeout_ms=max(1, int(remaining*1000)))
            if reply is not None and (reply.get('meta') or {}).get('request_id') == request_id:
                break
        result = reply['data']
        if result.get('type') != 'vla_action' or result.get('ref_timestamp') != stamp:
            raise ValueError('ORA response does not identify the requested observation')
        raw = np.asarray(result['pred_action'])
        evidence['pred_action'] = raw.tolist()
        anchors = None
        if cfg['mode'] != 'absolute':
            anchors = proxy.ee_reference_poses(stamp, {s: (p['frame'], p['tcp']) for s, p in cfg['arms'].items()})
        goals = decode_targets(raw, cfg, anchors)
        evidence['ee_targets'] = {s: asdict(p) for s, p in goals.items()}
        solved = proxy.solve_ee_pose(stamp, goals)
        evidence['solutions'] = {s: asdict(p) for s, p in solved.items()}
        evidence['status'] = 'solved'
    except Exception as exc:
        evidence.update(status='rejected_or_incomplete', error=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        with output.open('x', encoding='utf-8') as stream:
            json.dump(evidence, stream, indent=2, ensure_ascii=False)
            stream.write('\n')
    return evidence


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera-config', required=True)
    p.add_argument('--pose-config', type=Path, required=True)
    p.add_argument('--model-action-config', type=Path, required=True)
    p.add_argument('--server-host', required=True)
    p.add_argument('--server-port', type=int, required=True)
    p.add_argument('--instruction', required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--confirm-exclusive-devices', action='store_true')
    args = p.parse_args()
    if not args.confirm_exclusive_devices or args.output.exists():
        p.error('confirm 5761 and camera availability and choose a new output file')
    if not 0 < args.server_port < 65536:
        p.error('invalid server port')
    model = json.loads(args.model_action_config.read_text())
    validate_config(model)
    from client.core.zmq_client import ZMQClient
    from client.robots.robot_proxy import RobotProxy
    from conf.robots_conf import get_tianji_config
    from conf.zmq_conf import get_vla_zmq_config
    from ml_collections import ConfigDict
    cfg = get_tianji_config()
    cfg.observation_mode = 'whole_body'
    cfg.camera_config = args.camera_config
    cfg.enable_motion = False
    cfg.ee_pose = ConfigDict(json.loads(args.pose_config.read_text()))
    zcfg = get_vla_zmq_config()
    zcfg.ip, zcfg.port = args.server_host, str(args.server_port)
    with ExitStack() as stack:
        transport = stack.enter_context(closing(ZMQClient(zcfg)))
        proxy = stack.enter_context(closing(RobotProxy('tianji', cfg)))
        proxy.start_observe()
        exchange_once(proxy, transport, model, args.instruction, args.output, timeout_s=25)
    print(f'pose solve evidence: {args.output}')


if __name__ == '__main__':
    main()

"""Collect synchronized read-only evidence through the formal OpenRAIL proxy."""
import argparse
from contextlib import closing
import json
from pathlib import Path
import time

import cv2
import numpy as np

ROLES = ('head', 'hand_left', 'hand_right')


def save_rgb(path, rgb):
    if rgb.shape != (360, 640, 3) or rgb.dtype != np.uint8:
        raise ValueError('expected native 640x360 uint8 RGB')
    if not cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
        raise OSError(path)


def main():
    from client.robots.robot_proxy import RobotProxy
    from conf.robots_conf import get_tianji_config
    p = argparse.ArgumentParser(description=__doc__)
    for key in ('camera-config', 'output', 'reference', 'reset-trajectory'):
        p.add_argument('--' + key, type=Path, required=True)
    p.add_argument('--seconds', type=float, default=30.)
    a = p.parse_args()
    if not 0 < a.seconds <= 600:
        p.error('--seconds must be in (0, 600]')
    a.output.mkdir(mode=0o700, parents=True, exist_ok=False)
    with np.load(a.reference, allow_pickle=False) as ref:
        if int(ref['seed']) != 200002000:
            raise ValueError('unexpected reference seed')
        for role, rgb in zip(ROLES, ref['rgb'], strict=True):
            save_rgb(a.output / f'F5-{role}.png', rgb)
        model_state = ref['state'].tolist()
    with np.load(a.reset_trajectory, allow_pickle=False) as ref:
        reset_q = np.asarray(ref['ctrl'][0, :14], dtype=float)
    cfg = get_tianji_config()
    cfg.observation_mode, cfg.enable_motion = 'whole_body', False
    cfg.camera_config, cfg.include_readonly_evidence = str(a.camera_config), True
    n, last, until = 0, 0, 0.0
    spans = []
    with (a.output / 'observations.jsonl').open('x') as f, closing(RobotProxy('tianji', cfg, startup_timeout=45)) as proxy:
        startup = time.monotonic() + 45
        while not n or time.monotonic() < until:
            obs = proxy.retrieve_observation()
            if obs is None:
                if not n and time.monotonic() >= startup:
                    raise TimeoutError('no valid whole-body sample')
                time.sleep(.002)
                continue
            stamp = int(obs['ref_timestamp'])
            if stamp <= last:
                raise ValueError('non-advancing reference')
            ev = obs['readonly_evidence']
            timing = ev['timing']
            if not timing or any(x['reused'] for x in timing.values()):
                raise ValueError('reused device sample')
            for role in ROLES:
                spec = ev['active_profiles'][role]['color']
                if (spec['width'], spec['height'], spec['fps'], spec['format'].split('.')[-1]) != (640, 360, 30, 'rgb8'):
                    raise ValueError(f'unexpected active profile: {role}: {spec}')
            state = np.asarray(obs['obs.state'], dtype=float)
            if state.shape != (16,) or not np.isfinite(state).all():
                raise ValueError('invalid state')
            if n == 0:
                for role in ROLES:
                    save_rgb(a.output / f'live-{role}.png', obs['cam.' + role])
                initial = dict(start_feedback_rad=state[:14].tolist(), trajectory_ctrl0_rad=reset_q.tolist(),
                               difference_without_sign_zero_calibration_rad=(state[:14]-reset_q).tolist(),
                               offline_reference_state=model_state)
                (a.output / 'initial.json').write_text(json.dumps(initial, indent=2))
                until = time.monotonic() + a.seconds
            f.write(json.dumps(dict(ref_timestamp_ns=stamp, receive_monotonic_ns=time.monotonic_ns(),
                                    joints_rad=state[:14].tolist(), evidence=ev)) + '\n')
            camera_rx = [x['received_monotonic_ns'] for x in ev['camera_frames'].values()]
            spans.append((max(camera_rx)-min(camera_rx))/1e6)
            n, last = n+1, stamp
    result = dict(whole_body=True, enable_motion=False, nonreused_samples=n,
                  observation_fps=n/a.seconds,
                  measurement_seconds=a.seconds, camera_host_rx_span_ms_percentiles=np.percentile(spans, [50,95,100]).tolist())
    (a.output/'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()

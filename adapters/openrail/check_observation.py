"""Read-only Tianji/OpenRAIL integration smoke check (owns one proxy)."""
import argparse
from contextlib import closing
import json
import math
from numbers import Integral
from pathlib import Path
import time

import numpy as np

from robot_integration.parameters.camera import load_settings


def check(proxy, expected, *, samples, timeout, now=time.monotonic, pause=time.sleep):
    deadline = now() + timeout
    first = previous = None
    count = 0
    while count < samples and now() < deadline:
        observation = proxy.retrieve_observation()
        if observation is None:
            pause(0.005)
            continue
        camera_keys = {key for key in observation if key.startswith('cam.')}
        if missing := set(expected) - camera_keys:
            raise ValueError(f'whole-body observation missing camera keys: {sorted(missing)}')
        if unexpected := camera_keys - set(expected):
            raise ValueError(f'unexpected camera keys: {sorted(unexpected)}')
        for key, shape in expected.items():
            image = observation[key]
            if not isinstance(image, np.ndarray) or image.shape != shape or image.dtype != np.uint8:
                raise ValueError(f'{key}: expected RGB uint8 {shape}')
        for key, size in [('obs.state', 16), ('obs.velocity', 14)]:
            value = np.asarray(observation.get(key))
            if value.shape != (size,) or value.dtype.kind not in 'iuf' or not np.isfinite(value).all():
                raise ValueError(f'{key}: expected {size} finite numeric values')
        stamp = observation.get('ref_timestamp')
        if (not isinstance(stamp, Integral) or isinstance(stamp, bool) or stamp <= 0
                or (previous is not None and stamp <= previous)):
            raise ValueError('invalid or non-advancing ref_timestamp')
        if first is None:
            first = int(stamp)
        previous = int(stamp)
        count += 1
    if count < samples:
        raise TimeoutError(f'only {count}/{samples} whole-body observations within {timeout:g}s')
    return {'smoke_passed': True, 'samples': count, 'camera_shapes': expected,
            'first_ref_timestamp_ns': first, 'last_ref_timestamp_ns': previous,
            'state_dim': 16, 'velocity_dim': 14,
            'performance_accepted': False, 'motion_tested': False}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-config', required=True, type=Path)
    parser.add_argument('--samples', type=int, default=30)
    parser.add_argument('--timeout', type=float, default=60.)
    parser.add_argument('--confirm-exclusive-devices', action='store_true',
                        help='Confirm cameras and the single-subscriber 5761 are idle')
    args = parser.parse_args(argv)
    if args.samples < 1 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('positive sample count and finite positive timeout required')
    if not args.confirm_exclusive_devices:
        parser.error('verify cameras and 5761 are free before opening a test session')
    try:
        from client.robots.robot_proxy import RobotProxy
        from conf.robots_conf import get_tianji_config

        settings = load_settings(args.camera_config)
        cameras = {cam.name: cam for cam in settings.cameras}
        if settings.roles is None:
            raise ValueError('camera config has no three-role mapping')
        expected = {}
        for role, name in zip(('head', 'hand_left', 'hand_right'), settings.roles.names(), strict=True):
            source = cameras[name]
            if not source.enable_color:
                raise ValueError(f'{name} has color disabled')
            expected['cam.' + role] = (source.height, source.width, 3)
        config = get_tianji_config()
        # Require the production constructor to consume these configuration keys.
        config.observation_mode = 'whole_body'
        config.camera_config = str(args.camera_config.resolve())
        config.enable_motion = False
        with closing(RobotProxy('tianji', config, startup_timeout=args.timeout)) as proxy:
            result = check(proxy, expected, samples=args.samples, timeout=args.timeout)
        print(json.dumps(result))
    except (ImportError, KeyError, OSError, RuntimeError, ValueError, TimeoutError) as exc:
        print(json.dumps({'smoke_passed': False, 'error': str(exc)}))
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

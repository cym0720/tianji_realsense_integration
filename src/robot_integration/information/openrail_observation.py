"""Read-only mapping from a synchronized V2 observation to OpenRAIL keys."""
from dataclasses import asdict

import numpy as np

from .camera import RGBDFrame


CAMERA_ROLES = ('head', 'hand_left', 'hand_right')


def camera_bindings(observation, roles=None):
    devices = CAMERA_ROLES if roles is None else roles.names()
    if len(set(devices)) != 3 or set(devices) != set(observation.cameras.frames):
        raise ValueError('camera roles must map exactly to the three synchronized devices')
    return dict(zip(CAMERA_ROLES, devices))


def openrail_observation(observation, *, camera_roles=None):
    if observation is None or not observation.business_valid:
        return None
    left, right = (observation.arms[s] for s in ('left', 'right'))
    result = {
        'ref_timestamp': observation.reference_time_ns,
        'obs.state': np.asarray(left.positions_rad + right.positions_rad + tuple(
            observation.grippers[s].position_raw / 1000 for s in ('left', 'right')), dtype=np.float32),
        'obs.velocity': np.asarray(left.velocities_rad_s + right.velocities_rad_s, dtype=np.float32),
    }
    for role, device in camera_bindings(observation, camera_roles).items():
        frame = observation.cameras.frames[device]
        if isinstance(frame, RGBDFrame):
            result['cam.'+role] = frame.color.image
            result['depth.'+role] = frame.depth.image
        else:
            result['cam.'+role] = frame.image
    return result


def timing_evidence(observation, *, camera_roles=None):
    bindings = camera_bindings(observation, camera_roles)
    depth = {}
    canonical_timing = {name: asdict(point) for name, point in observation.timing.items()
                        if not name.startswith('camera.')}
    for role, device in bindings.items():
        camera = 'camera.' + device
        canonical_timing['camera.' + role] = asdict(observation.timing[camera])
        frame = observation.cameras.frames[device]
        if isinstance(frame, RGBDFrame):
            canonical_timing['camera.' + role + '.depth'] = asdict(observation.timing[camera + '.depth'])
            depth[role] = dict(scale_m=frame.depth.depth_scale_m, aligned_to=frame.depth.aligned_to)
    return dict(timing=canonical_timing, camera_bindings=bindings,
                grippers={side: asdict(g) for side, g in observation.grippers.items()},
                arm_errors={side: a.error_code for side, a in observation.arms.items()},
                depth=depth, time_basis=observation.time_basis, clock_generation=observation.clock_generation,
                clock_age_ns=observation.clock_age_ns, minimum_rtt_ns=observation.minimum_rtt_ns,
                fit_residual_ns=observation.fit_residual_ns)

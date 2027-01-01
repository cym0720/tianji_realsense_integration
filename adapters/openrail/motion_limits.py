"""Conservative host contract for the deployed shared service (not an SDK measurement)."""
import math
from pathlib import Path
import yaml


def settings():
    return yaml.safe_load((Path(__file__).resolve().parents[2]/'configs/robots/tianji/motion-limits.yaml').read_text())


def positive(x):
    if type(x) not in (int,float) or not math.isfinite(x) or x<=0: raise ValueError('invalid motion bound')
    return x


def checked_profiles(cfg, axes, *, reset_only=False):
    # HELLO has no rate advertisement. Pin to the installed service revision;
    # a YAML change alone must never raise the controller envelope.
    if cfg['service']!={'speed_percent':3,'acceleration_percent':2} or len(axes)!=14:
        raise ValueError('unverified shared service contract')
    margin=positive(cfg['service_margin'])
    if margin>.8: raise ValueError('insufficient service margin')
    v=min(positive(a[0]) for a in axes)*.03
    acc=min(positive(a[1]) for a in axes)*.02
    out={}
    # Live rolling policy uses its own verified service profile, not the older 4 deg/s policy.
    modes = ('reset',) if reset_only else ('policy', 'reset')
    for mode in modes:
        p=cfg[mode]
        if positive(p['speed_deg_s'])>min(4,v*margin) or positive(p['accel_deg_s2'])>acc*margin:
            raise ValueError(f'{mode}: incompatible with validated stage or shared service')
        out[mode]=dict(p)
    return out


def bounds(profile):
    return tuple(math.radians(positive(profile[k])) for k in ('speed_deg_s','accel_deg_s2'))

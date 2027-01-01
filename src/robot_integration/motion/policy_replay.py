"""Sample a time-scaled, endpoint-resting OpenRAIL-style joint spline."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class JointReplay:
    times_s: np.ndarray
    positions_rad: np.ndarray
    collision_samples_rad: np.ndarray
    duration_s: float
    speed_scale: float
    peak_speed_rad_s: float
    peak_acceleration_rad_s2: float


def plan_joint_replay(start, waypoints, *, raw_fps, speed, period_s,
                      velocity_limit, acceleration_limit, lower, upper,
                      max_duration_s=120.):
    """Return a spline that includes the start, all knots and exact end.

    Like OpenRAIL interpolation, each dimension uses SciPy CubicSpline. Endpoint
    velocities are zero. Duration is extended as needed for analytic velocity
    and acceleration bounds. This does not assess collisions or feedback.
    """
    from scipy.interpolate import CubicSpline
    q0 = np.asarray(start, dtype=float)
    q = np.asarray(waypoints, dtype=float)
    if q0.ndim != 1 or q0.size == 0 or q.ndim != 2 or q.shape[1] != q0.size or not len(q):
        raise ValueError('expected start (D,) and waypoints (N,D)')
    if not np.isfinite(q0).all() or not np.isfinite(q).all():
        raise ValueError('nonfinite trajectory')
    def vector(value, name, *, positive=False):
        try: out = np.broadcast_to(np.asarray(value, dtype=float), q0.shape)
        except ValueError as exc: raise ValueError('invalid '+name) from exc
        if not np.isfinite(out).all() or (positive and np.any(out <= 0)):
            raise ValueError('invalid '+name)
        return out
    lo, hi = vector(lower,'lower'), vector(upper,'upper')
    vl, al = vector(velocity_limit,'velocity',positive=True), vector(acceleration_limit,'acceleration',positive=True)
    if np.any(lo >= hi): raise ValueError('invalid joint limits')
    if any(not math.isfinite(float(x)) or float(x)<=0 for x in (raw_fps,speed,period_s,max_duration_s)):
        raise ValueError('invalid timing')
    points=np.vstack([q0,q])
    if np.any(points < lo) or np.any(points > hi): raise ValueError('joint waypoint outside limits')
    original=np.arange(len(points),dtype=float)/(raw_fps*speed)
    spl=CubicSpline(original,points,axis=0,bc_type=((1,np.zeros_like(q0)),(1,np.zeros_like(q0))))
    vel_ratio=acc_ratio=peak_v=peak_a=0.
    for j in range(q0.size):
        s=CubicSpline(original,points[:,j],bc_type=((1,0.),(1,0.)))
        extrema=s.derivative().roots(extrapolate=False)
        if np.any(s(extrema)<lo[j]-1e-12) or np.any(s(extrema)>hi[j]+1e-12):
            raise ValueError(f'interpolated joint {j} outside limits')
        knots=np.unique(np.r_[original,s.derivative(2).roots(extrapolate=False)])
        v=float(np.max(abs(s(knots,1))))
        a=float(np.max(abs(s(original,2))))
        peak_v=max(peak_v,v); peak_a=max(peak_a,a)
        vel_ratio=max(vel_ratio,v/vl[j]); acc_ratio=max(acc_ratio,a/al[j])
    factor=max(1.,vel_ratio,math.sqrt(acc_ratio))
    ticks=math.ceil(original[-1]*factor/period_s)
    if ticks<1 or ticks*period_s>max_duration_s: raise ValueError('trajectory duration exceeds budget')
    factor=ticks*period_s/original[-1]
    times=np.arange(ticks+1,dtype=float)*period_s
    positions=spl(times/factor)
    positions[0],positions[-1]=q0,q[-1]
    check_times=np.linspace(0.,float(times[-1]),ticks*4+1)
    collision_samples=spl(check_times/factor)
    return JointReplay(times,positions,collision_samples,float(times[-1]),factor,
                       peak_v/factor,peak_a/(factor*factor))

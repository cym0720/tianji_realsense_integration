"""Upper-computer trajectory planning for the shared controller service."""
from __future__ import annotations

import math
import logging
import time
import numpy as np

from robot_integration.motion import smoothstep_interpolate
from .timed_runner import run_timed_trajectory
from .trajectory import validate_position_limits

# Commissioning target rate, with margin below the controller's independently
# loaded joint velocity limits. This is not a collision or torque guarantee.
_MAX_SPEED_RAD_S = math.radians(0.5)
logger = logging.getLogger(__name__)


def build_playback(trajectory, origins, *, max_speed_rad_s=_MAX_SPEED_RAD_S, fps=30):
    """Return times and points for a smooth return and all recorded targets.

    Both arms use one shared time base. The recorded segment is slowed only as
    much as necessary for the configured commissioning speed; its complete
    sequence of points is retained.
    """
    if not math.isfinite(max_speed_rad_s) or max_speed_rad_s <= 0:
        raise ValueError("max speed must be finite and positive")
    start = np.asarray([origins["A"], origins["B"]], dtype=float)
    if start.shape != (2, 7) or not np.isfinite(start).all():
        raise ValueError("fresh positions for both seven-joint arms are required")
    target = np.asarray(trajectory.positions_rad, dtype=float)
    times = np.asarray(trajectory.times_s, dtype=float)
    if target.ndim != 3 or target.shape[1:] != (2, 7) or not len(target) or len(times) != len(target):
        raise ValueError("invalid trajectory shape")
    if not np.isfinite(target).all() or not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("invalid trajectory values or timestamps")
    # Smoothstep peak velocity is 1.5 * displacement / duration. The extra
    # margin avoids floating-point boundary effects; the controller enforces
    # its own independent velocity limit.
    duration = max(5.0, 1.5 * float(np.max(np.abs(target[0] - start))) / (max_speed_rad_s * 0.99))
    transition_time, transition = smoothstep_interpolate(start, target[0], duration, fps)
    if len(times) == 1:
        return transition_time, transition
    relative = times - times[0]
    peak = float(np.max(np.abs(np.diff(target, axis=0)) / np.diff(relative)[:, None, None]))
    if not math.isfinite(peak):
        raise ValueError("trajectory velocity is too large to plan")
    scale = max(1.0, peak / (max_speed_rad_s * 0.99))
    scaled = relative * scale
    if not np.isfinite(scaled).all():
        raise ValueError("scaled trajectory duration is too large")
    # Time stretching can make adjacent recorded points seconds apart. Fill
    # those gaps with linear setpoints, retaining every recorded endpoint,
    # so the SDK is not asked to traverse each whole gap at its own speed.
    raw_intervals = np.ceil(np.diff(scaled) * fps)
    if not np.isfinite(raw_intervals).all() or np.any(raw_intervals > 1_000_000):
        raise ValueError("planned trajectory exceeds one million points")
    intervals = np.maximum(1, raw_intervals).astype(np.int64)
    if int(intervals.sum()) + len(transition_time) > 1_000_000:
        raise ValueError("planned trajectory exceeds one million points")
    segments_t, segments_p = [transition_time], [transition]
    for i, count in enumerate(intervals):
        fraction = np.arange(1, int(count) + 1, dtype=float) / int(count)
        segments_t.append(duration + scaled[i] + fraction * (scaled[i + 1] - scaled[i]))
        segments_p.append(target[i] + fraction[:, None, None] * (target[i + 1] - target[i]))
    return np.concatenate(segments_t), np.concatenate(segments_p)


class _TrajectoryDriver:
    def __init__(self, robot, client):
        self.robot, self.client = robot, client

    def get_state(self, arm):
        return self.robot.get_state(arm)

    def send_joint_targets(self, targets):
        self.client.send_joint_target(targets)


def play_on_controller(trajectory, config, robot, client, *, max_speed_rad_s=_MAX_SPEED_RAD_S, max_delay_s=0.1,
                       max_tracking_error_rad=0.08, max_state_age_s=0.3):
    """Run validated dual-arm points; exceptions close the session at caller.

    Controller ``begin_motion`` confirms position mode. A lost connection or
    failed feedback aborts; neither this function nor the client retries a
    command with unknown outcome.
    """
    if not math.isfinite(max_speed_rad_s) or not 0 < max_speed_rad_s <= math.radians(4):
        raise ValueError("commissioning speed must be greater than 0 and at most 4 degrees/s")
    if config.read_only:
        raise PermissionError("robot config is read-only")
    if set(config.arms) != {"A", "B"}:
        raise ValueError("the current controller protocol requires both arms")
    validate_position_limits(trajectory, ("left", "right"), config)
    client.begin_motion()
    deadline = time.monotonic() + 3
    while True:
        try:
            states = {arm: robot.get_state(arm) for arm in ("A", "B")}
        except TimeoutError:
            states = {}
        if len(states) == 2 and all(state.mode == 1 and state.error_code == 0 for state in states.values()):
            break
        if time.monotonic() >= deadline:
            raise TimeoutError("position mode not confirmed by host telemetry")
        time.sleep(0.02)
    origins = {arm: states[arm].positions_rad for arm in states}
    times, points = build_playback(trajectory, origins, max_speed_rad_s=max_speed_rad_s)
    logger.info("Trajectory %s: %d targets, planned duration %.2f s, speed cap %.2f deg/s; return-to-start and recorded timing may be slowed",
                trajectory.name, len(times), times[-1], math.degrees(max_speed_rad_s))
    targets = {"A": points[:, 0, :].tolist(), "B": points[:, 1, :].tolist()}
    count = run_timed_trajectory(
        _TrajectoryDriver(robot, client), times.tolist(), targets, origins,
        config.joint_limits_rad, max_delay_s=max_delay_s,
        max_tracking_error_rad=max_tracking_error_rad, max_state_age_s=max_state_age_s,
    )
    client.finish_motion()
    logger.info("Trajectory %s completed: %d targets", trajectory.name, count)
    return count, float(times[-1])

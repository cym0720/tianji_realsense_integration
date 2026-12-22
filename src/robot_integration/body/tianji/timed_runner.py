"""Send validated raw joint targets on monotonic deadlines without catch-up bursts.

This function does not connect to hardware or change controller modes. An
exception aborts the sequence, but cannot guarantee that hardware stops; the
caller is responsible for any required stop or recovery action.
"""
import math
import time
from collections.abc import Mapping


def run_timed_trajectory(
    driver,
    times_s,
    targets,
    initial_positions,
    joint_limits,
    *,
    max_delay_s,
    max_tracking_error_rad,
    max_state_age_s,
    clock=time.monotonic,
    sleep=time.sleep,
):
    """Send per-arm seven-joint targets at relative times, in radians.

    ``targets`` maps each selected arm to one 7-value tuple per timestamp.
    ``driver`` must provide ``get_state(arm)`` and
    ``send_joint_targets({arm: seven_radian_tuple, ...})``. State timestamps
    are host monotonic nanoseconds as in :class:`ArmState`.
    """
    def finite_number(value, label):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{label} must be finite")
        return float(value)

    if not isinstance(targets, Mapping) or not targets or not isinstance(initial_positions, Mapping) or not isinstance(joint_limits, Mapping):
        raise ValueError("targets, initial_positions, and joint_limits must be non-empty mappings")
    arms = tuple(targets)
    if set(arms) != set(initial_positions) or set(arms) != set(joint_limits) or any(a not in ("A", "B") for a in arms):
        raise ValueError("targets, initial_positions, and joint_limits must have matching A/B arms")
    times = tuple(finite_number(t, "timestamp") for t in times_s)
    if not times or times[0] < 0 or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("timestamps must be non-empty, non-negative, and strictly increasing")
    delay = finite_number(max_delay_s, "max_delay_s")
    tracking = finite_number(max_tracking_error_rad, "max_tracking_error_rad")
    age_limit = finite_number(max_state_age_s, "max_state_age_s")
    if delay < 0 or tracking < 0 or age_limit <= 0:
        raise ValueError("delay and tracking limits must be non-negative; state age must be positive")

    initial, limits, series = {}, {}, {}
    for arm in arms:
        initial[arm] = tuple(finite_number(v, f"{arm} initial position") for v in initial_positions[arm])
        if len(initial[arm]) != 7:
            raise ValueError(f"{arm} initial position must have seven joints")
        try:
            limits[arm] = tuple((finite_number(lo, "joint lower limit"), finite_number(hi, "joint upper limit")) for lo, hi in joint_limits[arm])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{arm} joint limits must contain seven finite pairs") from exc
        if len(limits[arm]) != 7 or any(lo > hi for lo, hi in limits[arm]):
            raise ValueError(f"{arm} joint limits must contain seven ordered pairs")
        if len(targets[arm]) != len(times):
            raise ValueError(f"{arm} must have one target per timestamp")
        rows = []
        for row in targets[arm]:
            values = tuple(finite_number(v, f"{arm} target") for v in row)
            if len(values) != 7:
                raise ValueError(f"{arm} targets must have seven joints")
            if any(not lo <= v <= hi for v, (lo, hi) in zip(values, limits[arm])):
                raise ValueError(f"{arm} target exceeds joint limits")
            rows.append(values)
        series[arm] = tuple(rows)

    start_time = clock()
    previous = dict(initial)
    last_send_at = None
    for index, relative_time in enumerate(times):
        deadline = start_time + (relative_time - times[0])
        # Do not compress subsequent intervals to catch up after a delayed
        # point: the controller checks velocity against real arrival time.
        if last_send_at is not None:
            deadline = max(deadline, last_send_at + (times[index] - times[index - 1]))
        remaining = deadline - clock()
        if remaining > 0:
            sleep(remaining)
        now = clock()
        lateness = now - deadline
        if lateness > delay:
            raise TimeoutError(f"trajectory deadline {index} missed by {lateness:.6f}s")
        batch = {arm: series[arm][index] for arm in arms}
        # Validate every arm before the batch write, so a bad second arm cannot
        # cause a partial send after the first arm has passed checks.
        for arm in arms:
            state = driver.get_state(arm)
            state_check_time = clock()
            received = getattr(state, "received_monotonic_ns", None)
            if (isinstance(received, bool) or not isinstance(received, int) or
                    state_check_time - received / 1e9 > age_limit or received / 1e9 > state_check_time):
                raise TimeoutError(f"arm {arm} feedback is stale or has an invalid timestamp")
            if getattr(state, "error_code", None) != 0 or getattr(state, "mode", None) != 1:
                raise RuntimeError(f"arm {arm} reports fault {getattr(state, 'error_code', None)} or unexpected mode {getattr(state, 'mode', None)}")
            positions = tuple(getattr(state, "positions_rad", ()))
            if len(positions) != 7 or any(not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v) for v in positions):
                raise ValueError(f"arm {arm} feedback is invalid")
            if any(abs(goal - current) > tracking for goal, current in zip(previous[arm], positions)):
                raise ValueError(f"arm {arm} tracking error exceeds max_tracking_error_rad")
            if any(not lo <= current <= hi for current, (lo, hi) in zip(positions, limits[arm])):
                raise ValueError(f"arm {arm} feedback exceeds joint limits")
        lateness = clock() - deadline
        if lateness > delay:
            raise TimeoutError(f"trajectory deadline {index} missed by {lateness:.6f}s during feedback checks")
        last_send_at = clock()
        driver.send_joint_targets(batch)
        previous = batch
    return len(times)

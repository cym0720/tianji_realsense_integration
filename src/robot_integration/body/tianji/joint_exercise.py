"""Preview small relative joint excursions from controller telemetry."""
import argparse
import math

from .config import load_tianji_config
from ...diagnostics.telemetry import open_telemetry, wait_status


def build_targets(start, limits, amplitude_rad):
    """For each joint, choose a direction inside the supplied verified limits."""
    if len(start) != 7 or len(limits) != 7 or not all(math.isfinite(v) for v in start):
        raise ValueError("seven finite positions and seven verified limits required")
    if not math.isfinite(amplitude_rad) or not 0 < amplitude_rad <= math.radians(10):
        raise ValueError("amplitude must be greater than 0 and at most 10 degrees")
    targets = []
    for axis, ((lo, hi), current) in enumerate(zip(limits, start)):
        if not math.isfinite(lo) or not math.isfinite(hi) or not lo <= current <= hi:
            raise ValueError(f"joint {axis + 1} initial position outside configured limits")
        if current + amplitude_rad <= hi:
            delta = amplitude_rad
        elif current - amplitude_rad >= lo:
            delta = -amplitude_rad
        else:
            raise ValueError(f"joint {axis + 1} lacks clearance within configured limits")
        values = list(start)
        values[axis] += delta
        targets.append(tuple(values))
    return targets


def run_exercise(driver, arm, limits, amplitude_rad):
    """Move each joint once and return to its original value after each move."""
    initial = driver.get_state(arm)
    if initial.error_code or initial.mode == 100:
        raise RuntimeError(f"arm {arm} reports a fault")
    if any(not math.isfinite(v) or abs(v) > math.radians(0.5) for v in initial.velocities_rad_s):
        raise RuntimeError(f"arm {arm} is not stationary")
    origin = tuple(initial.positions_rad)
    targets = build_targets(origin, limits, amplitude_rad)
    driver.prepare_position_mode(arm)
    for index, target in enumerate(targets):
        current = driver.get_state(arm)
        if any(abs(a - b) > driver.config.tolerance_rad for a, b in zip(current.positions_rad, origin)):
            raise RuntimeError(f"arm {arm} moved away from initial pose before joint {index + 1}")
        print(f"arm={arm} joint={index + 1} delta_deg={math.degrees(target[index] - origin[index]):.3f}", flush=True)
        reached = driver.move_joints(arm, target)
        print(f"  target reached: {reached.positions_rad}", flush=True)
        returned = driver.move_joints(arm, origin)
        print(f"  returned: {returned.positions_rad}", flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--arms", nargs="+", choices=("A", "B"), default=["A", "B"])
    parser.add_argument("--amplitude-deg", type=float, default=2.0)
    parser.add_argument("--execute", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.execute:
        parser.error("Direct execution retired; preview only. No command sent.")
    try:
        if len(set(args.arms)) != len(args.arms): raise ValueError("arms must be unique")
        angle = math.radians(args.amplitude_deg)
        if not math.isfinite(angle) or not 0 < angle <= math.radians(10): raise ValueError("amplitude must be in (0, 10] degrees")
        cfg = load_tianji_config(args.config)
        if any(a not in cfg.arms for a in args.arms): raise ValueError("selected arm is not configured")
        with open_telemetry(cfg) as rig:
            status = wait_status(rig, cfg.connect_timeout_s, arms=args.arms, grippers=())
            for arm in args.arms:
                state = status.arms[arm]
                print(f"arm={arm} mode={state.mode} error={state.error_code} position_deg={[round(math.degrees(v), 3) for v in state.positions_rad]}", flush=True)
                if arm in cfg.joint_limits_rad:
                    targets = build_targets(state.positions_rad, cfg.joint_limits_rad[arm], angle)
                    print(f"  proposed_delta_deg={[round(math.degrees(t[i] - state.positions_rad[i]), 3) for i, t in enumerate(targets)]}", flush=True)
                else:
                    print("  verified joint limits missing; no targets generated", flush=True)
            print("Read-only preview; no mode or motion commands sent.")
        return 0
    except (OSError, ValueError, RuntimeError, TimeoutError, ImportError) as exc:
        parser.exit(1, f"Exercise failed: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())

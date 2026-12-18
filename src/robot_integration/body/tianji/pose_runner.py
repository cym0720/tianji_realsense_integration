"""Offline pose preview and opt-in execution through the existing Tianji driver."""
import argparse
import math
import yaml

from .config import load_tianji_config
from .driver import TianjiDriver
from .poses import load_pose_library


def validate_target(pose, config):
    for arm, target in pose.arms.items():
        if arm not in config.arms:
            raise ValueError(f"arm {arm} is not configured")
        limits = config.joint_limits_rad.get(arm)
        if limits is not None and any(not lo <= v <= hi for v, (lo, hi) in zip(target, limits)):
            raise ValueError(f"arm {arm} target exceeds configured joint limits")


def execute_pose(pose, config, max_step_rad, driver_factory=TianjiDriver):
    """Check all targets before controller writes, then execute one SDK batch."""
    validate_target(pose, config)
    if config.read_only:
        raise PermissionError("robot configuration is read-only")
    if config.speed_percent is None or config.acceleration_percent is None:
        raise ValueError("verified speed and acceleration are required")
    if any(arm not in config.joint_limits_rad for arm in pose.arms):
        raise ValueError("verified joint limits are required for every selected arm")
    if isinstance(max_step_rad, bool) or not isinstance(max_step_rad, (int, float)) or not math.isfinite(max_step_rad) or max_step_rad <= 0:
        raise ValueError("max_step_rad must be finite and positive")
    with driver_factory(config) as driver:
        def check_feedback():
            for arm, target in pose.arms.items():
                state = driver.get_state(arm)
                if state.error_code != 0 or state.mode == 100:
                    raise RuntimeError(f"arm {arm} reports fault {state.error_code}, mode {state.mode}")
                if len(state.positions_rad) != 7 or any(not math.isfinite(v) for v in state.positions_rad):
                    raise ValueError(f"arm {arm} feedback is invalid")
                if any(abs(goal - current) > max_step_rad for goal, current in zip(target, state.positions_rad)):
                    raise ValueError(f"arm {arm} target exceeds max_step_rad from current feedback")

        # Check all arms before writes and again after changing modes.
        check_feedback()
        for arm in pose.arms:
            driver.prepare_position_mode(arm)
        check_feedback()
        return driver.move_arms(dict(pose.arms))


def main(argv=None):
    parser = argparse.ArgumentParser(description="Preview or execute a named Tianji joint pose (radians).")
    parser.add_argument("--poses", required=True, help="pose library YAML")
    parser.add_argument("--config", help="Tianji robot YAML (required for a pose)")
    parser.add_argument("--pose", help="pose name; omit to list")
    parser.add_argument("--arms", nargs="+", choices=("A", "B"), help="select arms in the pose")
    parser.add_argument("--execute", action="store_true", help="connect and command the real robot")
    parser.add_argument("--max-step-rad", type=float, help="required with --execute; max change per joint")
    args = parser.parse_args(argv)
    try:
        library = load_pose_library(args.poses)
        if args.pose is None:
            if args.execute or args.arms or args.max_step_rad is not None:
                parser.error("--pose is required with execution or arm selection")
            for name, pose in library.items():
                print(f"{name}: {', '.join(pose.arms)}")
            if not library:
                print("Pose library is empty.")
            return 0
        if not args.config:
            parser.error("--config is required with --pose")
        if args.pose not in library:
            raise ValueError(f"unknown pose: {args.pose}")
        pose = library[args.pose].select(tuple(args.arms) if args.arms else None)
        config = load_tianji_config(args.config)
        validate_target(pose, config)
        print(f"Pose {pose.name} (rad):")
        for arm, target in pose.arms.items():
            print(f"  {arm}: {list(target)}")
        if not args.execute:
            if args.max_step_rad is not None:
                parser.error("--max-step-rad requires --execute")
            print("Preview only; no robot connection. Limits and execution readiness require verification.")
            return 0
        if args.max_step_rad is None:
            parser.error("--execute requires --max-step-rad")
        result = execute_pose(pose, config, args.max_step_rad)
        for arm, state in result.items():
            print(f"  {arm} reached: {list(state.positions_rad)} rad")
        return 0
    except (OSError, ValueError, RuntimeError, TimeoutError, ImportError, yaml.YAMLError) as exc:
        parser.exit(1, f"Error: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())

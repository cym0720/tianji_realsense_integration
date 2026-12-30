"""Inspect Marvin manual joint trajectories and preview a return to their start.

Commands use radians; execution requires a separately verified control path.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import logging
import math
from pathlib import Path
import time
from zipfile import BadZipFile, ZipFile

import numpy as np
import yaml

from robot_integration.motion import smoothstep_interpolate
from .config import load_tianji_config

_ARMS = {"left": ("A", 0), "right": ("B", 1)}
_ACTUATORS = [f"a{i}_{side}" for side in ("L", "R") for i in range(1, 8)]
_MAX_POINTS = 1_000_000
_PLAN_FPS = 30


@dataclass(frozen=True)
class JointTrajectory:
    name: str
    times_s: np.ndarray
    positions_rad: np.ndarray  # [point, left/right, joint]

    def select(self, start: int, end: int | None, stride: int) -> "JointTrajectory":
        length = len(self.times_s)
        end = length if end is None else end
        if not 0 <= start < end <= length or stride < 1:
            raise ValueError(f"invalid point range/stride for {length} points")
        indices = list(range(start, end, stride))
        if indices[-1] != end - 1:
            indices.append(end - 1)
        times = self.times_s[indices].copy()
        times -= times[0]
        return JointTrajectory(self.name, times, self.positions_rad[indices].copy())


def load_manual_trajectory(directory: str | Path) -> JointTrajectory:
    directory = Path(directory)
    with (directory / "meta.json").open(encoding="utf-8") as stream:
        meta = json.load(stream)
    if not isinstance(meta, dict):
        raise ValueError("expected a trajectory metadata object")
    if meta.get("schema") != "marvin-manual-v1" or meta.get("arms") != ["L", "R"]:
        raise ValueError("unsupported trajectory schema or arm order")
    # The v1 legacy schema has always used radians; do not guess or silently convert.
    if meta.get("units", "rad") != "rad":
        raise ValueError("marvin-manual-v1 joint positions must use radians (rad)")
    actuators = meta.get("actuators")
    if not isinstance(actuators, list) or actuators[:14] != _ACTUATORS:
        raise ValueError("trajectory joint actuator order does not match L1..L7, R1..R7")
    archive = directory / "trajectory.npz"
    # Bound the uncompressed size of the two arrays we will actually read.
    with ZipFile(archive) as zipped:
        for name, columns, max_rows in (("time.npy", None, _MAX_POINTS + 1),
                                        ("ctrl.npy", 16, _MAX_POINTS)):
            entry = zipped.getinfo(name)
            if entry.file_size > max_rows * (columns or 1) * 8 + 10_000:
                raise ValueError("trajectory input exceeds the one million point budget")
            # np.load may allocate from an array header, not the ZIP byte count.
            with zipped.open(entry) as stream:
                version = np.lib.format.read_magic(stream)
                readers = {(1, 0): np.lib.format.read_array_header_1_0,
                           (2, 0): np.lib.format.read_array_header_2_0}
                if version not in readers:
                    raise ValueError("unsupported trajectory array format")
                shape, _, dtype = readers[version](stream)
                if (len(shape) != (1 if columns is None else 2) or
                        (columns is not None and shape[1] != columns) or
                        dtype.kind not in "iuf" or dtype.itemsize > 8):
                    raise ValueError(f"invalid trajectory array shape or type: {name}")
                if not 0 <= shape[0] <= max_rows:
                    raise ValueError("trajectory input exceeds the one million point budget")
                if entry.file_size - stream.tell() != math.prod(shape) * dtype.itemsize:
                    raise ValueError(f"trajectory array data size does not match header: {name}")
    with np.load(archive, allow_pickle=False) as data:
        times, commands = data["time"], data["ctrl"]
    times, commands = times.astype(np.float64, copy=False), commands.astype(np.float64, copy=False)
    if (times.ndim != 1 or commands.ndim != 2 or commands.shape[1] != 16 or
            len(times) != len(commands) + 1 or not len(commands)):
        raise ValueError("expected N+1 times and N x 16 applied control samples")
    if not np.all(np.isfinite(times)) or not np.all(np.isfinite(commands)):
        raise ValueError("trajectory contains non-finite values")
    if np.any(np.diff(times) <= 0):
        raise ValueError("trajectory times must be strictly increasing")
    # ctrl[i] is the final applied sample over [time[i], time[i+1]].
    positions = commands[:, :14].reshape(-1, 2, 7).copy()
    return JointTrajectory(str(meta.get("name", directory.name)), times[1:].copy(), positions)


def measure_excursion(trajectory: JointTrajectory, sides: tuple[str, ...], origins=None):
    """Return each joint's largest change relative to the supplied positions."""
    result = {}
    for side in sides:
        arm, index = _ARMS[side]
        points = trajectory.positions_rad[:, index, :]
        origin = points[0] if origins is None else np.asarray(origins[arm], dtype=float)
        if origin.shape != (7,) or not np.all(np.isfinite(origin)):
            raise ValueError(f"{arm} feedback must have seven finite joints")
        result[arm] = np.max(np.abs(points - origin), axis=0)
    return result


def _check_known_limits(trajectory, sides, joint_limits):
    missing = []
    for side in sides:
        arm, index = _ARMS[side]
        limits = joint_limits.get(arm)
        if limits is None:
            missing.append(arm)
            continue
        limits = np.asarray(limits, dtype=float)
        if (limits.shape != (7, 2) or not np.isfinite(limits).all() or
                np.any(limits[:, 0] > limits[:, 1])):
            raise ValueError(f"{arm} requires seven verified joint limits")
        points = trajectory.positions_rad[:, index, :]
        bad = (points < limits[:, 0]) | (points > limits[:, 1])
        if np.any(bad):
            point, joint = np.argwhere(bad)[0]
            raise ValueError(f"{side}/{arm} joint {joint + 1} exceeds configured position limits at point {point}")
    return tuple(missing)


def validate_position_limits(trajectory: JointTrajectory, sides: tuple[str, ...], config):
    """Require limits for every selected arm and check all raw targets."""
    missing = _check_known_limits(trajectory, sides, config.joint_limits_rad)
    if missing:
        raise ValueError(f"{', '.join(missing)} requires seven verified joint limits")


@dataclass(frozen=True)
class StaticTrajectoryPreflight:
    unverified_arms: tuple[str, ...]
    minimum_planned_points: int
    scaled_recorded_duration_s: float


def recorded_plan_budget(times, target, max_speed_rad_s, fps):
    """Use the same segment subdivision in static preview and final playback."""
    if not math.isfinite(max_speed_rad_s) or max_speed_rad_s <= 0 or type(fps) is not int or fps <= 0:
        raise ValueError("playback speed and rate must be positive")
    with np.errstate(over='ignore', invalid='ignore', divide='ignore'):
        relative = times - times[0]
        deltas = np.diff(relative)
        if not np.isfinite(relative).all() or np.any(deltas <= 0):
            raise ValueError("trajectory times must remain strictly increasing and finite")
        peak = float(np.max(np.abs(np.diff(target, axis=0)) / deltas[:, None, None], initial=0.))
        scale = max(1., peak / (max_speed_rad_s * .99))
        scaled = relative * scale
        raw_intervals = np.ceil(np.diff(scaled) * fps)
    if (not np.isfinite(scaled).all() or not np.isfinite(raw_intervals).all() or
            np.any(raw_intervals > _MAX_POINTS)):
        raise ValueError("planned trajectory exceeds one million points")
    intervals = np.maximum(1, raw_intervals).astype(np.int64)
    return scaled, intervals


def preflight_trajectory(trajectory, sides, joint_limits, *, max_speed_rad_s=math.radians(.5)):
    """Check origin-independent facts only; a pass does not authorize playback."""
    if not sides or len(set(sides)) != len(sides) or any(side not in _ARMS for side in sides):
        raise ValueError("select one or both known sides")
    times, points = trajectory.times_s, trajectory.positions_rad
    if (times.ndim != 1 or not 1 <= len(times) <= _MAX_POINTS or points.shape != (len(times), 2, 7) or
            not np.isfinite(times).all() or not np.isfinite(points).all()):
        raise ValueError("invalid or oversized trajectory arrays")
    missing = _check_known_limits(trajectory, sides, joint_limits)
    scaled, intervals = recorded_plan_budget(times, points[:, [_ARMS[side][1] for side in sides], :],
                                            max_speed_rad_s, _PLAN_FPS)
    minimum = 5 * _PLAN_FPS + 1 + int(intervals.sum())
    if minimum > _MAX_POINTS:
        raise ValueError("planned trajectory exceeds one million points before live origin is included")
    return StaticTrajectoryPreflight(missing, minimum, float(scaled[-1]))


def plan_return_to_start(trajectory: JointTrajectory, sides: tuple[str, ...], origins,
                         duration_s: float = 5.0, fps: int = 30):
    """Plan a cubic smoothstep from live feedback to the first trajectory point.

    These are planned positions, not evidence that the controller can execute
    them at the requested period. The full path remains bounded from feedback.
    """
    measure_excursion(trajectory, sides, origins)
    return {
        _ARMS[side][0]: smoothstep_interpolate(
            origins[_ARMS[side][0]], trajectory.positions_rad[0, _ARMS[side][1], :],
            duration_s, fps
        )[1]
        for side in sides
    }


def check_current(trajectory: JointTrajectory, sides: tuple[str, ...], config, max_speed_deg_s=0.5):
    """Compare the complete selected path with read-only live feedback."""
    from robot_integration.rig import Rig

    missing = _check_known_limits(trajectory, sides, config.joint_limits_rad)
    if missing:
        print(f"Position limits not verified for: {', '.join(missing)}; configured sides were checked.")
    else:
        print("All selected raw targets are within the configured joint position limits.")
    with Rig.from_controller(config.ip, 5761) as rig:
        deadline = time.monotonic() + 5
        required = {_ARMS[side][0] for side in sides}
        while time.monotonic() < deadline:
            status = rig.get_whole_body_status()
            if required.issubset(status.arms):
                break
            time.sleep(.1)
        else:
            raise TimeoutError("fresh feedback for selected arms was not received")
        origins = {arm: status.arms[arm].positions_rad for arm in required}
        for arm in sorted(required):
            state = status.arms[arm]
            print(f"{arm}: mode={state.mode} error={state.error_code}")
        for side in sides:
            arm, index = _ARMS[side]
            diff = np.abs(trajectory.positions_rad[:, index, :] - np.asarray(origins[arm]))
            print(f"{side}/{arm}: current_deg={np.round(np.degrees(origins[arm]), 2).tolist()} "
                  f"max_from_current_deg={np.round(np.degrees(np.max(diff, axis=0)), 2).tolist()}")
        measure_excursion(trajectory, sides, origins)
        if set(sides) == {"left", "right"}:
            from .controller_playback import build_playback
            times, points = build_playback(trajectory, origins, max_speed_rad_s=math.radians(max_speed_deg_s))
            print(f"low-speed playback preview: {len(points)} targets over {times[-1]:.1f} s; "
                  "includes return-to-start and time-scaled recorded trajectory")
        else:
            plan = plan_return_to_start(trajectory, sides, origins)
            print(f"single-arm return preview: {len(next(iter(plan.values())))} points over 5 s; "
                  "current shared control playback requires both arms")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Inspect or execute a Marvin manual joint trajectory.")
    parser.add_argument("directory", type=Path, help="directory containing meta.json and trajectory.npz")
    parser.add_argument("--arm", choices=("left", "right", "both"), default="both")
    parser.add_argument("--start", type=int, default=0, help="first control sample (inclusive)")
    parser.add_argument("--end", type=int, help="last control sample (exclusive)")
    parser.add_argument("--stride", type=int, default=1, help="use every Nth sample, preserving the endpoint")
    parser.add_argument("--config", default="configs/robots/tianji/robot.local.yaml", help="robot YAML with verified limits and playback settings")
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--preflight", action="store_true", help="static check with local config; never connect to devices")
    actions.add_argument("--check-current", action="store_true", help="compare with live read-only controller state")
    parser.add_argument("--execute", action="store_true", help="execute via an established local SSH control tunnel")
    parser.add_argument("--confirm-joint-mapping", action="store_true",
                        help="confirm L/R joint order, direction and zero match A/B")
    args = parser.parse_args(argv)
    if args.preflight and args.execute:
        parser.error("--preflight cannot be combined with --execute")
    sides = ("left", "right") if args.arm == "both" else (args.arm,)
    try:
        full = load_manual_trajectory(args.directory)
        selected = full.select(args.start, args.end, args.stride)
        safety_path = full.select(args.start, args.end, 1)
        if args.preflight:
            cfg = load_tianji_config(args.config)
            result = preflight_trajectory(safety_path, sides, cfg.joint_limits_rad,
                                          max_speed_rad_s=math.radians(cfg.playback_max_speed_deg_s))
            print(f"Offline only: minimum planned points={result.minimum_planned_points}; "
                  f"scaled recorded duration={result.scaled_recorded_duration_s:.3f}s; "
                  f"unverified limits={result.unverified_arms}; live origin and readiness not checked")
            return 0
        print(f"{selected.name}: {len(full.times_s)} original points; {len(selected.times_s)} selected; "
              f"recorded interval {selected.times_s[-1]:.2f} s")
        for side in sides:
            arm, index = _ARMS[side]
            points = safety_path.positions_rad[:, index, :]
            print(f"{side}/{arm}: start_deg={np.round(np.degrees(points[0]), 2).tolist()} "
                  f"excursion_deg={np.round(np.degrees(np.max(np.abs(points - points[0]), axis=0)), 2).tolist()}")
            if len(points) >= 2:
                velocity = np.diff(points, axis=0) / np.diff(safety_path.times_s)[:, None]
                print(f"  peak_velocity_deg_s={np.round(np.degrees(np.max(np.abs(velocity), axis=0)), 2).tolist()}")
                if len(velocity) >= 2:
                    midpoints = (safety_path.times_s[1:] + safety_path.times_s[:-1]) / 2
                    acceleration = np.diff(velocity, axis=0) / np.diff(midpoints)[:, None]
                    print(f"  peak_acceleration_deg_s2={np.round(np.degrees(np.max(np.abs(acceleration), axis=0)), 2).tolist()}")
        print("Source: simulated applied joint commands; gripper, carton and torque are not replayed.")
        if args.check_current:
            check_config = load_tianji_config(args.config)
            check_current(safety_path, sides, check_config, check_config.playback_max_speed_deg_s)
        if not args.execute:
            print("Preview only; execution may slow the recorded timing to satisfy the commissioning speed limit.")
            return 0
        if not args.confirm_joint_mapping:
            parser.error("--execute requires --confirm-joint-mapping")
        if sides != ("left", "right") or args.stride != 1:
            parser.error("--execute currently requires both arms and --stride 1")
        from robot_integration.controller_client.control import ControllerControlClient
        from robot_integration.rig import Rig
        from .controller_playback import play_on_controller
        config = load_tianji_config(args.config)
        from robot_integration.logging_config import configure_logging
        configure_logging(config.logging)
        logging.getLogger(__name__).info("Starting trajectory execution: %s", args.directory)
        # Wait for fresh read-only telemetry before requesting control.
        with Rig.from_controller(config.ip, 5761) as rig:
            deadline = time.monotonic() + 5
            while True:
                try:
                    rig.robot.get_state("A"); rig.robot.get_state("B")
                    break
                except TimeoutError:
                    if time.monotonic() >= deadline:
                        raise TimeoutError("fresh dual-arm telemetry unavailable")
                    time.sleep(.05)
            with ControllerControlClient(port=config.control_port, timeout_s=8) as client:
                count, duration = play_on_controller(safety_path, config, rig.robot, client, max_speed_rad_s=math.radians(config.playback_max_speed_deg_s))
                print(f"Completed {count} targets; planned duration {duration:.2f} s")
        return 0
    except (OSError, KeyError, ValueError, RuntimeError, TimeoutError, ImportError, BadZipFile, yaml.YAMLError) as exc:
        if args.execute:
            logging.getLogger(__name__).exception("Trajectory execution failed")
        parser.exit(1, f"Error: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())

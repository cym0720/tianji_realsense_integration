"""Inspect Marvin manual joint trajectories and preview a return to their start.

Commands use radians; execution requires a separately verified control path.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time

import numpy as np
import yaml

from .config import load_tianji_config

_ARMS = {"left": ("A", 0), "right": ("B", 1)}
_MAX_EXCURSION_RAD = math.radians(10)
_ACTUATORS = [f"a{i}_{side}" for side in ("L", "R") for i in range(1, 8)]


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
    if meta.get("schema") != "marvin-manual-v1" or meta.get("arms") != ["L", "R"]:
        raise ValueError("unsupported trajectory schema or arm order")
    if meta.get("actuators", [])[:14] != _ACTUATORS:
        raise ValueError("trajectory joint actuator order does not match L1..L7, R1..R7")
    with np.load(directory / "trajectory.npz", allow_pickle=False) as data:
        times = np.asarray(data["time"], dtype=np.float64)
        commands = np.asarray(data["ctrl"], dtype=np.float64)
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


def validate_excursion(trajectory: JointTrajectory, sides: tuple[str, ...], origins=None):
    """Require every commanded point to remain within 10 degrees of origin."""
    for side in sides:
        arm, index = _ARMS[side]
        points = trajectory.positions_rad[:, index, :]
        origin = points[0] if origins is None else np.asarray(origins[arm], dtype=float)
        if origin.shape != (7,) or not np.all(np.isfinite(origin)):
            raise ValueError(f"{arm} feedback must have seven finite joints")
        delta = np.max(np.abs(points - origin), axis=0)
        if np.any(delta > _MAX_EXCURSION_RAD + 1e-9):
            joint = int(np.argmax(delta))
            raise ValueError(f"{side}/{arm} joint {joint + 1} reaches {math.degrees(delta[joint]):.2f}° "
                             "from the starting position; authorized maximum is 10°")


def plan_return_to_start(trajectory: JointTrajectory, sides: tuple[str, ...], origins,
                         duration_s: float = 5.0, fps: float = 30.0):
    """Plan a cubic smoothstep from live feedback to the first trajectory point.

    These are planned positions, not evidence that the controller can execute
    them at the requested period. The full path remains bounded from feedback.
    """
    if not math.isfinite(duration_s) or not math.isfinite(fps) or duration_s <= 0 or fps <= 0:
        raise ValueError("duration and fps must be finite and positive")
    validate_excursion(trajectory, sides, origins)
    count = max(2, round(duration_s * fps) + 1)
    phase = np.linspace(0.0, 1.0, count)
    blend = phase * phase * (3.0 - 2.0 * phase)
    return {
        _ARMS[side][0]: np.asarray(origins[_ARMS[side][0]], dtype=float)[None, :] +
        blend[:, None] * (trajectory.positions_rad[0, _ARMS[side][1], :] -
                          np.asarray(origins[_ARMS[side][0]], dtype=float))[None, :]
        for side in sides
    }


def check_current(trajectory: JointTrajectory, sides: tuple[str, ...], host: str):
    """Compare the complete selected path with read-only live feedback."""
    from robot_integration.rig import Rig

    with Rig.from_controller(host, 5761) as rig:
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
        validate_excursion(trajectory, sides, origins)
        plan = plan_return_to_start(trajectory, sides, origins)
        print(f"return-to-start preview: {len(next(iter(plan.values())))} points over 5 s; "
              "execution timing and control handoff not yet verified")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Inspect a Marvin manual joint trajectory; execution is not yet available.")
    parser.add_argument("directory", type=Path, help="directory containing meta.json and trajectory.npz")
    parser.add_argument("--arm", choices=("left", "right", "both"), default="both")
    parser.add_argument("--start", type=int, default=0, help="first control sample (inclusive)")
    parser.add_argument("--end", type=int, help="last control sample (exclusive)")
    parser.add_argument("--stride", type=int, default=10, help="use every Nth sample, preserving the endpoint")
    parser.add_argument("--config", help="robot YAML with verified limits and speed")
    parser.add_argument("--check-current", action="store_true", help="compare with live read-only controller state")
    parser.add_argument("--execute", action="store_true", help="reserved; execution is not yet available")
    parser.add_argument("--confirm-joint-mapping", action="store_true",
                        help="confirm L/R joint order, direction and zero match A/B")
    args = parser.parse_args(argv)
    sides = ("left", "right") if args.arm == "both" else (args.arm,)
    try:
        full = load_manual_trajectory(args.directory)
        selected = full.select(args.start, args.end, args.stride)
        safety_path = full.select(args.start, args.end, 1)
        print(f"{selected.name}: {len(full.times_s)} original points; {len(selected.times_s)} selected; "
              f"recorded interval {selected.times_s[-1]:.2f} s")
        for side in sides:
            arm, index = _ARMS[side]
            points = selected.positions_rad[:, index, :]
            print(f"{side}/{arm}: start_deg={np.round(np.degrees(points[0]), 2).tolist()} "
                  f"excursion_deg={np.round(np.degrees(np.max(np.abs(points - points[0]), axis=0)), 2).tolist()}")
        print("Source: simulated applied joint commands; gripper, carton and torque are not replayed.")
        if args.check_current:
            if not args.config:
                parser.error("--check-current requires --config")
            check_current(safety_path, sides, load_tianji_config(args.config).ip)
        if not args.execute:
            print("Preview only; position mode waypoint playback does not preserve original timing.")
            return 0
        if not args.config or not args.confirm_joint_mapping:
            parser.error("--execute requires --config and --confirm-joint-mapping")
        raise RuntimeError("trajectory execution is not ready: SDK ownership handoff is unverified")
    except (OSError, KeyError, ValueError, RuntimeError, TimeoutError, ImportError, yaml.YAMLError) as exc:
        parser.exit(1, f"Error: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())

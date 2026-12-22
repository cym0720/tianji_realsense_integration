#!/usr/bin/env python3
"""Read whole-body status or send basic commands through the Rig facade.

subcommands:
  status         read arms, grippers and health (read-only)
  stop           soft-stop the configured arms (works in read-only mode)
  init-grippers  home both grippers — PHYSICALLY MOVES THE FINGERS
  move           send arm joint targets and/or gripper positions — MOVES THE ROBOT

Movement subcommands need --writable plus a robot config whose
joint_limits_rad / speed_percent / acceleration_percent are verified values.
"""
import argparse
import sys
import time
from dataclasses import replace

from robot_integration.body.tianji.config import load_tianji_config
from robot_integration.rig import Rig
from robot_integration.logging_config import configure_logging


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-config", default="configs/robots/tianji/robot.local.yaml")
    parser.add_argument("--cameras", metavar="PROFILE",
                        help="also start cameras with this profile (e.g. preview_usb2)")
    parser.add_argument("--writable", action="store_true",
                        help="allow motion (otherwise the Rig is read-only)")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("status", help="print whole-body status")
    sub.add_parser("stop", help="soft-stop the configured arms")

    init = sub.add_parser("init-grippers", help="home both grippers (moves fingers)")
    init.add_argument("--mode", choices=("home", "calibrate"), default="home")
    init.add_argument("--timeout", type=float, default=15.0)

    move = sub.add_parser("move", help="move arms and/or grippers")
    move.add_argument("--arm", nargs=8, metavar=("NAME", "J1", "J2", "J3", "J4", "J5", "J6", "J7"),
                      action="append", default=[],
                      help="arm name and seven radian targets, e.g. --arm A 0 0 0 0 0 0 0")
    move.add_argument("--gripper", nargs=2, metavar=("SIDE", "POS"),
                      action="append", default=[],
                      help="side and 0..1000 position, e.g. --gripper left 950")
    move.add_argument("--timeout", type=float, default=None)
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    config = load_tianji_config(args.robot_config)
    configure_logging(config.logging)
    if args.writable:
        config = replace(config, read_only=False)
    camera_settings = None
    if args.cameras:
        from robot_integration.parameters.camera import load_settings
        camera_settings = load_settings("configs/cameras/cameras.local.yaml", profile=args.cameras)

    with Rig.create(config, cameras_settings=camera_settings) as rig:
        if args.command == "status":
            frameset = None
            if args.cameras:
                # capture threads need a moment before the first matched frameset
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline:
                    frameset = rig.get_latest_frameset()
                    if frameset is not None:
                        break
                    time.sleep(0.05)
            status = rig.get_whole_body_status()
            print(f"read_only={status.read_only} timestamp_ns={status.timestamp_ns}")
            for arm, state in status.arms.items():
                print(f"arm {arm}: mode={state.mode} error={state.error_code} "
                      f"pos={[round(v, 4) for v in state.positions_rad]}")
            for side, state in status.grippers.items():
                print(f"gripper {side}: pos={state.position_raw} "
                      f"init={state.initialization_state} grasp={state.grasp_state}")
            for key, value in status.health.items():
                print(f"health {key}: {value}")
            if args.cameras:
                print(f"frameset: {None if frameset is None else dict(frameset.skew_ns)}")
            return 0

        if args.command == "stop":
            rig.stop()
            print("soft stop sent")
            return 0

        if args.command == "init-grippers":
            print("home both grippers — ensure fingers are clear; Ctrl-C to abort")
            states = rig.initialize_grippers(mode=args.mode, timeout_s=args.timeout)
            for side, state in states.items():
                print(f"gripper {side}: init={state.initialization_state} pos={state.position_raw}")
            return 0

        if args.command == "move":
            arms = {}
            for name, *values in args.arm:
                arms[name] = [float(v) for v in values]
            grippers = {side: int(pos) for side, pos in args.gripper}
            if not arms and not grippers:
                print("move needs --arm and/or --gripper", file=sys.stderr)
                return 2
            result = rig.move(arms=arms or None, grippers=grippers or None,
                              timeout_s=args.timeout)
            for arm, state in result.arms.items():
                print(f"arm {arm}: reached {[round(v, 4) for v in state.positions_rad]}")
            for side, state in result.grippers.items():
                print(f"gripper {side}: read back pos={state.position_raw}")
            print(f"duration_s={result.duration_s:.3f}")
            return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())

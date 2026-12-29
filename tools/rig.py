#!/usr/bin/env python3
"""Read arms and grippers from the controller status service. No motion or stop API."""
import argparse

from robot_integration.body.tianji.config import load_tianji_config
from robot_integration.diagnostics.telemetry import open_telemetry, wait_status
from robot_integration.logging_config import configure_logging


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-config', default='configs/robots/tianji/robot.local.yaml')
    parser.add_argument('--cameras', metavar='PROFILE')
    parser.add_argument('--writable', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('command', metavar='status')
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command != 'status' or args.writable:
        parser.error('status only; no command sent. Direct SDK disabled. This is NOT a stop interface.')
    config = load_tianji_config(args.robot_config)
    configure_logging(config.logging)
    settings = None
    if args.cameras:
        from robot_integration.parameters.camera import load_settings
        settings = load_settings('configs/cameras/cameras.local.yaml', profile=args.cameras)
    try:
        with open_telemetry(config, cameras_settings=settings) as rig:
            if rig.cameras is not None:
                if not rig.cameras.wait_until_ready(3.0):
                    raise TimeoutError("camera group not ready")
            status = wait_status(rig, config.connect_timeout_s, arms=config.arms)
            print(f'read_only={status.read_only} timestamp_ns={status.timestamp_ns}')
            for arm, state in status.arms.items():
                print(f'arm {arm}: mode={state.mode} error={state.error_code} '
                      f'pos={[round(v, 4) for v in state.positions_rad]}')
            for side, state in status.grippers.items():
                print(f'gripper {side}: pos={state.position_raw} '
                      f'init={state.initialization_state} grasp={state.grasp_state}')
            for key, value in status.health.items():
                print(f'health {key}: {value}')
            if args.cameras:
                frameset = rig.get_latest_frameset()
                print(f'frameset: {None if frameset is None else dict(frameset.skew_ns)}')
                if frameset is None:
                    return 1
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f'Status unavailable: {exc}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

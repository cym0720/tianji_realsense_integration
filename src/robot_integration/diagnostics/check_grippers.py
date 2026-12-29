"""Read both grippers from controller telemetry; no SDK, Modbus or motion."""
import argparse
from dataclasses import asdict
import json

from robot_integration.body.tianji.config import load_tianji_config
from .telemetry import open_telemetry, wait_status


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='configs/robots/tianji/robot.local.yaml')
    args = parser.parse_args(argv)
    config = load_tianji_config(args.config)
    try:
        with open_telemetry(config) as rig:
            status = wait_status(rig, config.connect_timeout_s, arms=())
            print(json.dumps({k: asdict(v) for k, v in status.grippers.items()}, indent=2))
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f'Gripper telemetry unavailable: {exc}\n')


if __name__ == '__main__':
    main()

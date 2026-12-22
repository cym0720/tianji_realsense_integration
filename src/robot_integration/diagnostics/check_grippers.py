#!/usr/bin/env python3
"""Read both installed AG grippers through one Tianji connection.

Left arm COM1 / ID 1 must be physically verified before running. This tool
sends Modbus read requests only and never initializes or moves a gripper.
"""
import argparse
from contextlib import ExitStack
from dataclasses import asdict, replace
import json

from robot_integration.body.tianji.config import load_tianji_config
from robot_integration.body.tianji.driver import TianjiDriver
from robot_integration.gripper.dh import left_ag160, right_ag160


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='configs/robots/tianji/robot.local.yaml')
    args = parser.parse_args(argv)
    config = replace(load_tianji_config(args.config), read_only=True)
    robot = TianjiDriver(config)
    try:
        robot.connect()
        with ExitStack() as stack:
            grippers = {'left': stack.enter_context(left_ag160(robot)),
                        'right': stack.enter_context(right_ag160(robot))}
            result = {name: asdict(gripper.read_state()) for name, gripper in grippers.items()}
            print(json.dumps(result, ensure_ascii=False, indent=2))
    finally:
        robot.close()


if __name__ == '__main__':
    main()

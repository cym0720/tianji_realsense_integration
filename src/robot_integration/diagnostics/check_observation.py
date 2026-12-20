#!/usr/bin/env python3
"""Read-only live camera, arm and gripper integration check (10 seconds)."""
import argparse
from contextlib import ExitStack
from dataclasses import replace
import time

from robot_integration.body.tianji.config import load_tianji_config
from robot_integration.body.tianji.driver import TianjiDriver
from robot_integration.camera.manager import CameraManager
from robot_integration.camera.rgbd import RGBDCameraAPI
from robot_integration.gripper.dh import left_ag160, right_ag160
from robot_integration.messaging.observation import ObservationSampler
from robot_integration.parameters.camera import load_settings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rgbd', action='store_true', help='use the rgbd_usb2 camera profile')
    parser.add_argument('--exercise', action='store_true', help='move each initialized gripper a small amount and return')
    args = parser.parse_args()
    settings = load_settings('configs/cameras/cameras.local.yaml', profile='rgbd_usb2' if args.rgbd else 'preview_usb2')
    cameras = CameraManager(settings)
    robot = TianjiDriver(replace(load_tianji_config('configs/robots/tianji/robot.local.yaml'), read_only=True))
    try:
        cameras.start()
        robot.connect()
        with ExitStack() as stack:
            grippers = {'left': stack.enter_context(left_ag160(robot, read_only=not args.exercise)),
                        'right': stack.enter_context(right_ag160(robot, read_only=not args.exercise))}
            sampler = ObservationSampler(robot, grippers, RGBDCameraAPI(cameras) if args.rgbd else cameras)
            deadline = time.monotonic() + 10
            complete = 0
            steps = None
            previous = None
            while time.monotonic() < deadline:
                obs = sampler.sample()
                if obs is None:
                    print('no complete observation within host-time skew limits', flush=True)
                else:
                    complete += 1
                    print('cameras=', list(obs.cameras.frames),
                          'arm_mode=', {k: v.mode for k, v in obs.arms.items()},
                          'arm_error=', {k: v.error_code for k, v in obs.arms.items()},
                          'joint_pos_rad=', {k: [round(x, 5) for x in v.positions_rad] for k, v in obs.arms.items()},
                          'joint_vel_rad_s=', {k: [round(x, 5) for x in v.velocities_rad_s] for k, v in obs.arms.items()},
                          'gripper_raw=', {k: v.position_raw for k, v in obs.grippers.items()},
                          'camera_skew_ms=', {k: round(v / 1e6, 2) for k, v in (obs.cameras.color_skew_ns if args.rgbd else obs.cameras.skew_ns).items()},
                          'host_skew_ms=', {k: round(v / 1e6, 2) for k, v in obs.skew_ns.items()}, flush=True)
                    if args.exercise:
                        if steps is None:
                            initial = {k: v.position_raw for k, v in obs.grippers.items()}
                            if any(v.initialization_state != 1 or v.grasp_state != 1 or not 970 <= v.position_raw <= 1000
                                   for v in obs.grippers.values()):
                                raise RuntimeError('grippers must be initialized, clear and near fully open')
                            steps = [('left', initial['left'] - 50), ('left', initial['left']),
                                     ('right', initial['right'] - 50), ('right', initial['right'])]
                        if previous is not None:
                            side, target = previous
                            state = obs.grippers[side]
                            if state.grasp_state in (2, 3):
                                raise RuntimeError(f'{side}: unexpected grasp state')
                            if state.grasp_state != 1 or abs(state.position_raw - target) > 10:
                                time.sleep(.2)
                                continue
                            previous = None
                        if steps:
                            side, target = steps.pop(0)
                            print('gripper command:', side, target, flush=True)
                            grippers[side].set_position(target)
                            previous = (side, target)
                time.sleep(.5 if args.exercise else 1)
            if not complete:
                raise RuntimeError('no complete observation during 10-second check')
            if args.exercise and (steps is None or steps or previous is not None):
                raise RuntimeError('gripper exercise did not complete; inspect current device state')
    finally:
        robot.close()
        cameras.stop()


if __name__ == '__main__':
    main()

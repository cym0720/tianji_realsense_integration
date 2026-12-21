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
from robot_integration.information.observation import ObservationSampler
from robot_integration.parameters.camera import load_settings
from robot_integration.timing.frame_stream import FrameStream
from robot_integration.timing.live_clock import ClockMonitor
from robot_integration.timing.ssh_clock import SSHClockSession


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rgbd', action='store_true', help='use the rgbd_usb2 camera profile')
    parser.add_argument('--exercise', action='store_true', help='move each initialized gripper a small amount and return')
    parser.add_argument('--controller-events', action='store_true', help='require live cross-host frame event alignment')
    args = parser.parse_args()
    settings = load_settings('configs/cameras/cameras.local.yaml', profile='rgbd_usb2' if args.rgbd else 'preview_usb2')
    cameras = CameraManager(settings)
    robot = TianjiDriver(replace(load_tianji_config('configs/robots/tianji/robot.local.yaml'), read_only=True))
    clock = ClockMonitor(SSHClockSession) if args.controller_events else None
    frames = FrameStream() if args.controller_events else None
    try:
        cameras.start()
        if clock is not None:
            clock.start()
            if not clock.wait_ready(25):
                raise RuntimeError(f'controller clock not ready: {clock.last_error}')
            frames.start()
        robot.connect()
        if frames is not None and not frames.wait_ready(20):
            raise RuntimeError(f'controller frame stream not ready: {frames.last_error}')
        with ExitStack() as stack:
            grippers = {'left': stack.enter_context(left_ag160(robot, read_only=not args.exercise)),
                        'right': stack.enter_context(right_ag160(robot, read_only=not args.exercise))}
            sampler = ObservationSampler(robot, grippers, RGBDCameraAPI(cameras) if args.rgbd else cameras,
                                         frame_events=None if frames is None else frames.events,
                                         controller_clock=None if clock is None else clock.tracker,
                                         require_controller_event=args.controller_events)
            deadline = time.monotonic() + 10
            complete = 0
            steps = None
            previous = None
            while time.monotonic() < deadline:
                obs = sampler.sample()
                if obs is None:
                    print('no complete observation within host-time skew limits',
                          'latest_controller_frame=', None if frames is None else frames.events.latest(),
                          'clock_ready=', None if clock is None else clock.tracker.estimate(time.monotonic_ns()) is not None,
                          'frame_error=', None if frames is None else frames.last_error, flush=True)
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
                    if obs.controller_frame is not None:
                        print('controller_frame=', obs.controller_frame.serial,
                              'controller_monotonic_ns=', obs.controller_frame.controller_monotonic_ns,
                              'mapped_host_ns=', obs.controller_frame.mapped_host_monotonic_ns,
                              'host_poll_ns=', obs.controller_frame.host_poll_monotonic_ns,
                              'event_to_camera_ms=', round((obs.controller_frame.mapped_host_monotonic_ns - obs.reference_time_ns) / 1e6, 3),
                              'mapped_to_poll_ms=', round(obs.controller_frame.mapped_to_host_poll_ns / 1e6, 3), flush=True)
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
        try:
            robot.close()
        finally:
            try:
                if frames is not None:
                    frames.stop()
            finally:
                try:
                    if clock is not None:
                        clock.stop()
                finally:
                    cameras.stop()


if __name__ == '__main__':
    main()

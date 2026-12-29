#!/usr/bin/env python3
"""Read-only live camera, arm and gripper integration check (10 seconds)."""
import argparse
from contextlib import ExitStack
import time

from .telemetry import open_telemetry, wait_status

from robot_integration.body.tianji.config import load_tianji_config
from robot_integration.camera.rgbd import RGBDCameraAPI
from robot_integration.information.observation import ObservationSampler
from robot_integration.parameters.camera import load_settings
from robot_integration.timing.frame_stream import FrameStream
from robot_integration.timing.live_clock import ClockMonitor
from robot_integration.timing.ssh_clock import SSHClockSession


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rgbd', action='store_true', help='use the rgbd_usb2 camera profile')
    parser.add_argument('--exercise', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--controller-events', action='store_true', help='require cross-host frame events')
    parser.add_argument('--config', default='configs/robots/tianji/robot.local.yaml')
    args = parser.parse_args(argv)
    if args.exercise:
        parser.error('read-only checks cannot exercise grippers; no command sent')
    config = load_tianji_config(args.config)
    if set(config.arms) != {'A', 'B'}:
        parser.error('whole-body observations require both arms')
    settings = load_settings('configs/cameras/cameras.local.yaml',
                             profile='rgbd_usb2' if args.rgbd else 'preview_usb2')
    with ExitStack() as stack:
        rig = stack.enter_context(open_telemetry(config, cameras_settings=settings))
        wait_status(rig, config.connect_timeout_s)
        clock = frames = None
        if args.controller_events:
            clock = ClockMonitor(SSHClockSession)
            stack.callback(clock.stop)
            clock.start()
            if not clock.wait_ready(25):
                raise RuntimeError(f'controller clock not ready: {clock.last_error}')
            frames = FrameStream()
            stack.callback(frames.stop)
            frames.start()
            if not frames.wait_ready(20):
                raise RuntimeError(f'controller frame stream not ready: {frames.last_error}')
        cameras = RGBDCameraAPI(rig.cameras) if args.rgbd else rig.cameras
        sampler = ObservationSampler(rig.robot, rig.grippers, cameras,
                                     frame_events=None if frames is None else frames.events,
                                     controller_clock=clock, require_controller_event=args.controller_events)
        deadline = time.monotonic() + 10
        complete = 0
        while time.monotonic() < deadline:
            obs = sampler.sample()
            if obs is None:
                print('no complete observation within host-time skew limits',
                      'latest_controller_frame=', None if frames is None else frames.events.latest(),
                      'clock_state=', None if clock is None else clock.health().state.value,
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
                          'host_receive_ns=', obs.controller_frame.host_poll_monotonic_ns,
                          'event_to_camera_ms=', round((obs.controller_frame.mapped_host_monotonic_ns - obs.reference_time_ns) / 1e6, 3),
                          'mapped_to_receive_ms=', round(obs.controller_frame.mapped_to_host_poll_ns / 1e6, 3), flush=True)
            time.sleep(1)
        if not complete:
            raise RuntimeError('no complete observation during 10-second check')


if __name__ == '__main__':
    main()

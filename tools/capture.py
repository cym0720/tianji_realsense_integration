#!/usr/bin/env python3
"""Show frame counts and approximate sync results; Ctrl-C to stop."""
import argparse
import logging
import time
from robot_integration.camera.manager import CameraManager
from robot_integration.logging_config import configure_logging
from robot_integration.camera.depth import DepthCameraAPI
from robot_integration.camera.rgbd import RGBDCameraAPI
from robot_integration.parameters.camera import load_settings


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("config", nargs="?", default="configs/cameras/cameras.local.yaml")
    parser.add_argument("--profile", help="named camera configuration profile")
    parser.add_argument("--duration", type=float, default=0, help="seconds; 0 runs until Ctrl-C")
    args = parser.parse_args()
    configure_logging()
    manager = CameraManager(load_settings(args.config, profile=args.profile))
    depth_api = DepthCameraAPI(manager)
    rgbd_api = RGBDCameraAPI(manager)
    try:
        manager.start()
        start = time.monotonic()
        previous_time = start
        previous_counts = {}
        previous_depth_counts = {}
        while not args.duration or time.monotonic() - start < args.duration:
            time.sleep(1)
            frames = manager.latest_frameset()
            skew = None if frames is None else {k: round(v / 1e6, 2) for k, v in frames.skew_ns.items()}
            depth_group = depth_api.latest_frameset()
            depth_skew = None if depth_group is None else {k: round(v / 1e6, 2) for k, v in depth_group.skew_ns.items()}
            rgbd_group = rgbd_api.latest_frameset()
            now = time.monotonic()
            health = manager.get_health()
            fps = {name: round((h.frames - previous_counts.get(name, 0)) / (now - previous_time), 2) for name, h in health.items()}
            depth_fps = {name: round((h.depth_frames - previous_depth_counts.get(name, 0)) / (now - previous_time), 2) for name, h in health.items()}
            previous_counts = {name: h.frames for name, h in health.items()}
            previous_depth_counts = {name: h.depth_frames for name, h in health.items()}
            previous_time = now
            print(f"color_fps={fps} depth_fps={depth_fps} health={health} color_receive_skew_ms={skew} depth_receive_skew_ms={depth_skew} rgbd_ready={rgbd_group is not None}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        manager.stop()


if __name__ == "__main__":
    main()

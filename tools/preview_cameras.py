#!/usr/bin/env python3
"""Show each camera's latest frame independently. Press Q or Esc to exit."""
import argparse
import logging
import time
import cv2
import numpy as np
from robot_integration.camera.manager import CameraManager
from robot_integration.logging_config import configure_logging
from robot_integration.parameters.camera import load_settings


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("config", nargs="?", default="configs/cameras/cameras.local.yaml")
    parser.add_argument("--profile", help="named camera configuration profile")
    args = parser.parse_args()
    configure_logging()
    cv2.setNumThreads(1)
    settings = load_settings(args.config, profile=args.profile)
    manager = CameraManager(settings)
    window = "RealSense debug - Q or Esc to exit"
    converted = {}
    fps = {}
    previous_counts = {}
    last_report = time.monotonic()
    try:
        manager.start()
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        while True:
            health = manager.get_health()
            now = time.monotonic()
            if now - last_report >= 1.0:
                elapsed = now - last_report
                fps = {name: (h.frames - previous_counts.get(name, 0)) / elapsed for name, h in health.items()}
                previous_counts = {name: h.frames for name, h in health.items()}
                last_report = now
                group = manager.latest_frameset()
                skew = None if group is None else {name: round(value / 1e6, 1) for name, value in group.skew_ns.items()}
                logging.info("receive_fps=%s receive_skew_ms=%s", {name: round(value, 1) for name, value in fps.items()}, skew)
            panels = []
            for config in settings.cameras:
                frame = manager.latest_frame(config.name)
                if frame is None:
                    panel = np.zeros((config.height, config.width, 3), dtype=np.uint8)
                    status = ("STALLED" if health[config.name].stalled else "WAITING") if health[config.name].connected else "OFFLINE"
                else:
                    # Convert only when a new frame arrives; overlay is drawn on a copy.
                    cached = converted.get(config.name)
                    if cached is None or cached[0] is not frame:
                        cached = (frame, cv2.cvtColor(frame.image, cv2.COLOR_RGB2BGR))
                        converted[config.name] = cached
                    panel = cached[1].copy()
                    age = (time.monotonic_ns() - frame.received_monotonic_ns) / 1e9
                    status = f"{'STALE ' if health[config.name].stalled else ''}{fps.get(config.name, 0):.1f}fps age {age:.1f}s"
                cv2.putText(panel, f"{config.name} {status}", (8, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
                panels.append(panel)
            cv2.imshow(window, np.hstack(panels))
            if cv2.waitKey(30) & 0xff in (27, ord('q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        manager.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

"""Depth visualization entry point: python -m robot_integration.camera.depth_preview."""
import argparse
import logging
import time

import numpy as np

from robot_integration.camera.depth import DepthCameraAPI
from robot_integration.camera.manager import CameraManager
from robot_integration.logging_config import configure_logging
from robot_integration.parameters.camera import load_settings


def main():
    parser = argparse.ArgumentParser(description="Preview native depth frames; press Q or Esc to exit")
    parser.add_argument("config", nargs="?", default="configs/cameras/cameras.local.yaml", help="camera YAML with depth enabled")
    parser.add_argument("--profile", help="named camera configuration profile")
    parser.add_argument("--min-m", type=float, default=0.05, help="near clipping distance for display only")
    parser.add_argument("--max-m", type=float, default=1.0, help="far clipping distance for display only")
    args = parser.parse_args()
    if not 0 <= args.min_m < args.max_m:
        parser.error("--max-m must be larger than non-negative --min-m")
    try:
        import cv2
    except ImportError as exc:
        raise SystemExit("Install the optional preview dependency: pip install opencv-python") from exc
    cv2.setNumThreads(1)
    configure_logging()
    settings = load_settings(args.config, profile=args.profile)
    if not all(c.depth.enabled for c in settings.cameras):
        parser.error("depth must be enabled on every configured camera")
    manager = CameraManager(settings)
    api = DepthCameraAPI(manager)
    window = "RealSense depth preview - Q or Esc to exit"
    try:
        manager.start()
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        while True:
            panels = []
            health = manager.get_health()
            for config in settings.cameras:
                f = api.latest_frame(config.name)
                if f is None:
                    panel = np.zeros((config.depth.height, config.depth.width, 3), np.uint8)
                    status = "STALLED" if health[config.name].stalled else "WAITING"
                else:
                    meters = f.to_meters()
                    valid = f.image != 0
                    values = np.clip((meters - args.min_m) / (args.max_m - args.min_m), 0, 1)
                    gray = (255 * (1 - values)).astype(np.uint8)
                    panel = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
                    panel[~valid] = 0
                    age = (time.monotonic_ns() - f.received_monotonic_ns) / 1e9
                    status = f"frame {f.number} age {age:.1f}s"
                    if health[config.name].stalled:
                        status = "STALE " + status
                # All panels have the same display height, regardless of source profiles.
                display_width = round(panel.shape[1] * 240 / panel.shape[0])
                panel = cv2.resize(panel, (display_width, 240), interpolation=cv2.INTER_NEAREST)
                cv2.putText(panel, f"{config.name} {status}", (5, 22), cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (255, 255, 255), 1, cv2.LINE_AA)
                panels.append(panel)
            cv2.imshow(window, np.hstack(panels))
            if cv2.waitKey(30) & 0xff in (27, ord("q")) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        manager.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

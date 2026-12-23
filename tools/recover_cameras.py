#!/usr/bin/env python3
"""Detect RealSense cameras wedged in a UVC EIO state and recover them.

Recovery re-enumerates the cameras through Windows usbipd (no root needed in
WSL) and leaves their serial numbers unchanged. See docs/devices/相机模块说明.md.
"""
import argparse
import sys

from robot_integration.camera.recovery import RecoveryError, probe_camera, recover
from robot_integration.parameters.camera import load_settings


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="configs/cameras/cameras.local.yaml",
                        help="camera configuration providing device serials")
    parser.add_argument("--no-recover", action="store_true",
                        help="only report status; never re-enumerate devices")
    args = parser.parse_args()

    settings = load_settings(args.config)
    names = {c.serial: c.name for c in settings.cameras}
    status = {serial: probe_camera(serial) for serial in names}
    for serial, state in status.items():
        print(f"{names[serial]} ({serial}): {state}")

    wedged = [serial for serial, state in status.items() if state != "ok"]
    if not wedged:
        print("all cameras OK")
        return 0
    if args.no_recover:
        print(f"{len(wedged)} camera(s) not OK; rerun without --no-recover to recover")
        return 1

    try:
        recover(names)
    except RecoveryError as exc:
        print(f"recovery failed: {exc}", file=sys.stderr)
        return 1
    print("USB re-enumeration done; re-probing")
    failed = 0
    for serial in names:
        state = probe_camera(serial)
        print(f"{names[serial]} ({serial}): {state}")
        if state != "ok":
            failed += 1
    if failed:
        print(f"{failed} camera(s) still not OK", file=sys.stderr)
        return 1
    print("all cameras OK after recovery")
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
import json
from robot_integration.camera.backends.realsense import list_devices

if __name__ == "__main__":
    devices = list_devices()
    print(json.dumps(devices, ensure_ascii=False, indent=2))
    if not devices:
        print("No RealSense SDK devices found; check USB access and video drivers.")

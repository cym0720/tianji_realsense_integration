#!/usr/bin/env python3
"""Create a local configuration once, using SDK device serials."""
import argparse
from pathlib import Path
import yaml
from robot_integration.camera.backends.realsense import list_devices


def make_config(devices, width=640, height=480, fps=30):
    d435 = sorted((d for d in devices if "D435I" in d.get("name", "").upper() or "DEPTH CAMERA 435I" in d.get("name", "").upper()), key=lambda d: d.get("serial", ""))
    d405 = sorted((d for d in devices if "D405" in d.get("name", "").upper() or "DEPTH CAMERA 405" in d.get("name", "").upper()), key=lambda d: d.get("serial", ""))
    if len(d435) != 1 or len(d405) != 2:
        raise ValueError(f"Expected exactly one D435i and two D405, found {len(d435)} and {len(d405)}; no configuration written")
    selected = d435 + d405
    serials = [d.get("serial", "") for d in selected]
    if not all(serials) or len(set(serials)) != 3:
        raise ValueError("SDK did not provide three unique serial numbers; no configuration written")
    template = Path(__file__).resolve().parents[1] / "configs/cameras/cameras.example.yaml"
    with template.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    config["devices"] = [dict(name=name, serial=serial)
                         for name, serial in zip(("d435i", "d405_a", "d405_b"), serials)]
    config["profiles"]["color"]["defaults"].update(width=width, height=height, fps=fps)
    return config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default="configs/cameras/cameras.local.yaml")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()
    if min(args.width, args.height, args.fps) <= 0:
        parser.error("width, height and fps must be positive")
    try:
        config = make_config(list_devices(), args.width, args.height, args.fps)
        output = Path(args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("x", encoding="utf-8") as f:
            f.write("# D405 A/B are sorted by serial; confirm physical placement before use.\n")
            yaml.safe_dump(config, f, allow_unicode=True, sort_keys=False)
    except (ValueError, FileExistsError) as exc:
        parser.exit(1, f"{exc}\n")
    print(f"Created {output}; D405 A/B are sorted by serial, not physical position.")
    for camera in config["devices"]:
        print(f"  {camera['name']}: {camera['serial']}")


if __name__ == "__main__":
    main()

"""Read gripper registers without initializing or moving the device."""
import argparse
from dataclasses import asdict, replace
import json

from .config import load_dh_config
from .driver import DHGripper


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", help="DH gripper configuration YAML")
    args = parser.parse_args(argv)
    try:
        cfg = replace(load_dh_config(args.config), read_only=True)
        with DHGripper(cfg) as gripper:
            print(json.dumps(asdict(gripper.read_state()), ensure_ascii=False, indent=2))
        return 0
    except (OSError, ValueError, RuntimeError, TimeoutError, ImportError) as exc:
        parser.exit(1, f"DH read-only check failed: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())

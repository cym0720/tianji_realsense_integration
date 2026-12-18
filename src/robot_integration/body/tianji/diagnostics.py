"""Read-only Tianji connection checks. No control or mode-change commands."""
import argparse
from dataclasses import replace
import json
import socket
import sys
import time

from .config import load_tianji_config
from .driver import TianjiDriver


def check_ssh_port(ip: str, timeout_s: float = 3.0) -> dict:
    """Check TCP port 22 only; it does not prove SDK connectivity."""
    try:
        with socket.create_connection((ip, 22), timeout=timeout_s):
            return {"ip": ip, "ssh_port": 22, "reachable": True}
    except OSError as exc:
        return {"ip": ip, "ssh_port": 22, "reachable": False, "error": str(exc)}


def check_sdk(config, duration_s: float = 3.0, driver_factory=TianjiDriver) -> dict:
    """Connect and observe state only. This occupies the vendor SDK connection."""
    if not 0 < duration_s <= 60:
        raise ValueError("duration must be in (0, 60] seconds")
    # Force read-only irrespective of the user's runtime robot configuration.
    driver = driver_factory(replace(config, read_only=True))
    with driver:
        initial = {arm: driver.get_state(arm) for arm in config.arms}
        time.sleep(duration_s)
        latest = {arm: driver.get_state(arm) for arm in config.arms}
        health = driver.get_health()
        arms = {}
        for arm in config.arms:
            state = latest[arm]
            arms[arm] = {
                "frame_serial": state.frame_serial,
                "frame_advanced": state.frame_serial != initial[arm].frame_serial,
                "positions_rad": state.positions_rad,
                "velocities_rad_s": state.velocities_rad_s,
                "mode": state.mode,
                "error_code": state.error_code,
                "feedback_age_ms": round((time.monotonic_ns() - state.received_monotonic_ns) / 1e6, 2),
            }
        if not all(item["frame_advanced"] for item in arms.values()):
            raise TimeoutError("feedback did not advance for every arm during the observation window")
        return {"ip": config.ip, "read_only": True, "duration_s": duration_s, "arms": arms, "health": health}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="configs/robots/tianji/robot.local.yaml")
    parser.add_argument("--sdk", action="store_true", help="connect to the vendor SDK and sample feedback (read-only)")
    parser.add_argument("--duration", type=float, default=3, help="SDK observation duration in seconds")
    args = parser.parse_args(argv)
    try:
        config = load_tianji_config(args.config)
        result = check_sdk(config, args.duration) if args.sdk else check_ssh_port(config.ip)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result.get("reachable", True) else 1
    except (OSError, RuntimeError, ValueError, TimeoutError, ImportError) as exc:
        print(f"Tianji check failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

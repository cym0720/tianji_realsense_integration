"""Read-only diagnostics. Never request motion or create a vendor connection."""
from dataclasses import replace
import time

from robot_integration.rig import Rig


def open_telemetry(config, *, cameras_settings=None):
    # A writable playback config must not make a diagnostic writable.
    return Rig.create(replace(config, read_only=True), cameras_settings=cameras_settings)


def wait_status(rig, timeout_s, *, arms=('A', 'B'), grippers=('left', 'right')):
    """Wait for the requested channels, not just the async reader thread."""
    deadline = time.monotonic() + timeout_s
    while True:
        status = rig.get_whole_body_status()
        missing = [f'arm.{a}' for a in arms if a not in status.arms]
        missing.extend(f'gripper.{s}' for s in grippers if s not in status.grippers)
        if status.health.get('connected') and not missing:
            return status
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f'no fresh controller telemetry for {missing}; health={dict(status.health)}')
        time.sleep(min(.05, remaining))

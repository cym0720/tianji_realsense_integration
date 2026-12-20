"""Recovery for RealSense cameras wedged in a UVC EIO state under WSL.

A wedged camera still enumerates, but every ``VIDIOC_S_FMT`` fails with
``errno=5`` because the camera firmware stalls the UVC probe control request
(``Failed to set UVC probe control : -32`` in dmesg, -EPIPE). The stall does
not self-heal (measured EIO for over 8 minutes), so the device must be
re-enumerated. Under WSL with usbipd-win this is a detach/attach cycle on the
Windows side; it requires no root inside WSL. After re-enumeration the serial
number is unchanged, so camera configurations stay valid.

``rs.device.hardware_reset()`` is not used here: on the vhci bus it drops the
device off the WSL bus entirely and still needs a usbipd attach to return.
"""
from __future__ import annotations

import logging
import os
import re
import subprocess
import time
from collections.abc import Callable, Iterable

logger = logging.getLogger(__name__)

DEFAULT_USBIPD = "/mnt/c/Program Files/usbipd-win/usbipd.exe"
_REALSENSE_BUSID = re.compile(r"^\s*(\d+-\d+)\s+8086:(?:0b3a|0b5b)\b")


class RecoveryError(RuntimeError):
    """Raised when usbipd recovery cannot run or cameras do not return."""


def usbipd_path() -> str:
    path = os.environ.get("USBIPD_EXE", DEFAULT_USBIPD)
    if not os.path.exists(path):
        raise RecoveryError(f"usbipd executable not found at {path}; set USBIPD_EXE")
    return path


def _usbipd(args: list[str], timeout_s: float = 30) -> subprocess.CompletedProcess:
    return subprocess.run([usbipd_path(), *args], capture_output=True, text=True, timeout=timeout_s)


def list_realsense_busids(run: Callable[..., subprocess.CompletedProcess] = _usbipd) -> list[str]:
    """Return usbipd busids of all attached Intel RealSense cameras."""
    result = run(["list"])
    if result.returncode != 0:
        raise RecoveryError(f"usbipd list failed: {(result.stderr or result.stdout).strip()}")
    busids = []
    for line in result.stdout.splitlines():
        match = _REALSENSE_BUSID.match(line)
        if match and match.group(1) not in busids:
            busids.append(match.group(1))
    return busids


def reset_busids(busids: Iterable[str], run: Callable[..., subprocess.CompletedProcess] = _usbipd,
                 settle_s: float = 1.0, sleep: Callable[[float], None] = time.sleep) -> None:
    """Detach then re-attach the given busids (equivalent to unplugging)."""
    busids = list(busids)
    if not busids:
        raise RecoveryError("no RealSense busids to reset")
    for busid in busids:
        # Detach of an already detached device fails; that state is fine.
        run(["detach", "--busid", busid])
    sleep(settle_s)
    for busid in busids:
        result = run(["attach", "--busid", busid, "--wsl"])
        if result.returncode != 0:
            raise RecoveryError(f"usbipd attach {busid} failed: {(result.stderr or result.stdout).strip()}")


def _query_serials() -> set[str]:
    import pyrealsense2 as rs
    try:
        return {d.get_info(rs.camera_info.serial_number) for d in rs.context().query_devices()}
    except RuntimeError:
        # Devices mid-enumeration make query_devices fail transiently
        # (e.g. "Cannot open '/dev/video0'"); treat as nothing present yet.
        return set()


def wait_for_serials(serials: Iterable[str], timeout_s: float = 15.0,
                     query: Callable[[], set[str]] | None = None,
                     sleep: Callable[[float], None] = time.sleep) -> set[str]:
    """Poll until every serial is visible again; return the still missing ones."""
    query = query or _query_serials
    wanted = set(serials)
    deadline = time.monotonic() + timeout_s
    missing = wanted - query()
    while missing and time.monotonic() < deadline:
        sleep(0.5)
        missing = wanted - query()
    return missing


def recover(serials: Iterable[str], settle_s: float = 1.0, timeout_s: float = 15.0,
            run: Callable[..., subprocess.CompletedProcess] = _usbipd,
            query: Callable[[], set[str]] | None = None,
            sleep: Callable[[float], None] = time.sleep) -> None:
    """Re-enumerate every RealSense camera and wait for ``serials`` to return.

    All RealSense devices are reset together: manager startup fails as a
    group, and usbipd cannot map a busid to a RealSense serial without
    detaching candidates one by one.
    """
    busids = list_realsense_busids(run)
    logger.warning("recovering wedged RealSense cameras via usbipd: %s", busids)
    reset_busids(busids, run=run, settle_s=settle_s, sleep=sleep)
    missing = wait_for_serials(serials, timeout_s=timeout_s, query=query, sleep=sleep)
    if missing:
        raise RecoveryError(f"cameras did not re-enumerate after reset: {sorted(missing)}")


def probe_camera(serial: str, width: int = 424, height: int = 240, fps: int = 30,
                 wait_ms: int = 2000) -> str:
    """Classify one camera: 'ok', 'eio', 'missing', 'no-frame' or 'error: ...'."""
    import pyrealsense2 as rs
    if serial not in _query_serials():
        return "missing"
    cfg = rs.config()
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.color, width, height, rs.format.rgb8, fps)
    pipeline = rs.pipeline()
    try:
        pipeline.start(cfg)
        ok, _ = pipeline.try_wait_for_frames(wait_ms)
        pipeline.stop()
        return "ok" if ok else "no-frame"
    except RuntimeError as exc:
        if "errno=5" in str(exc):
            return "eio"
        return f"error: {exc}"

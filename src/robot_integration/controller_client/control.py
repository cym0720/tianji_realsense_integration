"""Client for the controller motion channel.

The channel is deliberately separate from read-only telemetry. Use a verified
SSH tunnel to the controller's loopback endpoint. A transport failure after a
request is sent has an unknown outcome: this client never retries commands.
"""
from __future__ import annotations

import math
import re
import socket
from collections.abc import Mapping

_ID = re.compile(r"^[A-Za-z0-9_-]{1,32}$")
_MAX_LINE = 512


class ControlOutcomeUnknown(RuntimeError):
    """The controller may have acted but its response was not confirmed."""


class ControllerControlClient:
    def __init__(self, host: str = "127.0.0.1", port: int = 5762, *, timeout_s: float = 5.0):
        if host != "127.0.0.1":
            raise ValueError("use a local SSH forwarding endpoint")
        if not 1 <= port <= 65535 or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("invalid control port or timeout")
        self.host, self.port, self.timeout_s = host, port, timeout_s
        self._socket: socket.socket | None = None
        self._buffer = bytearray()
        self._session: str | None = None
        self._token: str | None = None
        self._sequence = 0
        self._used = False

    def connect(self):
        if self._socket is not None or self._used:
            raise RuntimeError("client instances support one connection and one session")
        self._socket = socket.create_connection((self.host, self.port), self.timeout_s)
        self._socket.settimeout(self.timeout_s)
        self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._used = True
        try:
            while b"\n" not in self._buffer:
                data = self._socket.recv(_MAX_LINE)
                if not data:
                    raise ConnectionError("controller closed before hello")
                self._buffer.extend(data)
                if len(self._buffer) > _MAX_LINE:
                    raise ValueError("controller hello too long")
            hello, _, rest = self._buffer.partition(b"\n")
            self._buffer = bytearray(rest)
            fields = hello.decode("ascii").split()
            if len(fields) != 2 or fields[0] != "HELLO" or not _ID.fullmatch(fields[1]):
                raise ValueError("invalid controller hello")
            self._token = fields[1]
        except (OSError, UnicodeError, ValueError):
            self.close()
            raise
        return self

    def _exchange(self, line: str, expected_sequence: int, accepted: str, *, keep_on_rejection: bool = False):
        sock = self._socket
        if sock is None or self._session is None:
            raise RuntimeError("control session is not connected")
        payload = line.encode("ascii")
        if len(payload) > _MAX_LINE:
            raise ValueError("control command exceeds maximum line length")
        rejection_reason = None
        try:
            sock.sendall(payload)
            while b"\n" not in self._buffer:
                data = sock.recv(_MAX_LINE)
                if not data:
                    raise ConnectionError("controller closed connection")
                self._buffer.extend(data)
                if len(self._buffer) > _MAX_LINE:
                    raise ValueError("response exceeds maximum line length")
            raw, _, rest = self._buffer.partition(b"\n")
            self._buffer = bytearray(rest)
            fields = raw.decode("ascii").split()
            if len(fields) not in (4, 5) or fields[:3] != ["RESULT", self._session, str(expected_sequence)]:
                raise ValueError("unexpected control response")
            status = fields[3]
            reason = fields[4] if len(fields) == 5 else "unspecified"
            if status == "outcome_unknown":
                raise ControlOutcomeUnknown(f"controller reports unknown outcome for sequence {expected_sequence}: {reason}")
            if status == "rejected":
                rejection_reason = reason
                raise PermissionError(f"controller rejected sequence {expected_sequence}: {reason}")
            if status != accepted:
                raise ValueError("unexpected control result")
            return reason
        except PermissionError as exc:
            if rejection_reason is None:
                self.close()
                raise ControlOutcomeUnknown(f"sequence {expected_sequence} outcome is unknown: {exc}") from exc
            if not keep_on_rejection or rejection_reason not in ("gripper_not_ready", "joint_target_required"):
                self.close()
            raise
        except (OSError, UnicodeError, ValueError, ControlOutcomeUnknown) as exc:
            self.close()
            raise ControlOutcomeUnknown(f"sequence {expected_sequence} outcome is unknown: {exc}") from exc

    def begin_motion(self, session_id: str | None = None):
        if self._socket is None or self._session is not None:
            raise RuntimeError("connect first; only one motion session per connection")
        session_id = session_id or self._token
        if session_id is None or session_id != self._token:
            raise ValueError("session id must match the server-issued connection token")
        self._session = session_id
        self._exchange(f"BEGIN {session_id}\n", 0, "accepted")

    def send_joint_target(self, targets_rad: Mapping[str, object]):
        if self._session is None or set(targets_rad) != {"A", "B"}:
            raise ValueError("session requires A and B joint targets")
        values = []
        for arm in ("A", "B"):
            row = tuple(targets_rad[arm])
            if len(row) != 7 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in row):
                raise ValueError(f"{arm} must contain seven finite joint angles")
            values.extend(float(v) for v in row)
        sequence = self._sequence + 1
        line = f"TARGET {self._session} {sequence} " + " ".join(format(v, ".17g") for v in values) + "\n"
        self._exchange(line, sequence, "accepted")
        self._sequence = sequence

    def send_gripper_target(self, arm: str, position_raw: int):
        """Request a raw position; acceptance confirms the write echo, not arrival."""
        if self._session is None:
            raise RuntimeError("motion session is not connected")
        if arm not in ("A", "B") or type(position_raw) is not int or not 0 <= position_raw <= 1000:
            raise ValueError("gripper target requires arm A/B and an integer position in 0..1000")
        sequence = self._sequence + 1
        self._exchange(f"GRIPPER {self._session} {sequence} {arm} {position_raw}\n",
                       sequence, "accepted", keep_on_rejection=True)
        self._sequence = sequence

    def cancel_before_target(self):
        """Cancel an acknowledged BEGIN without inventing a target or sending END."""
        if self._session is None or self._sequence != 0:
            raise RuntimeError("cancel requires an empty motion session")
        try:
            reason = self._exchange(f"CANCEL {self._session} 1\n", 1, "completed")
            if reason != "cancelled_before_target":
                raise ControlOutcomeUnknown("missing pre-target release confirmation")
        finally:
            self.close()

    def finish_motion(self):
        if self._session is None or self._sequence == 0:
            raise RuntimeError("no target has been accepted")
        sequence = self._sequence + 1
        self._exchange(f"END {self._session} {sequence}\n", sequence, "completed")
        self.close()

    def close(self):
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        self._buffer.clear()
        self._session = None
        self._token = None

    def __enter__(self):
        return self.connect()

    def __exit__(self, exc_type, exc, tb):
        self.close()

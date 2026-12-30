"""Threaded, read-only framed JSON telemetry client."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
from types import MappingProxyType
import copy
import json
import logging
import math
import socket
import struct
import threading
import time
from typing import Any, Callable

from ..information.controller import ControllerSnapshot, parse_snapshot

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class ReceivedMessage:
    """Most recently received object, with host receive time and connection id."""

    message: dict[str, Any]
    received_monotonic_ns: int
    connection_generation: int
    decoded_monotonic_ns: int | None = None
    snapshot: ControllerSnapshot | None = None


class ControllerClient:
    """Reconnect in the background and retain the newest valid telemetry.

    Frames are ``uint32_be length + UTF-8 JSON object``. Oversized, malformed,
    or non-object frames terminate that connection and trigger a reconnect.
    ``start`` is explicit and idempotent; ``close`` stops and joins the worker.
    There are intentionally no methods for sending data to the controller.
    """

    _FRAME_TIMEOUT_S = 2.0

    def __init__(self, host: str, port: int, *, max_message_bytes: int = 1_048_576,
                 reconnect_initial_s: float = 0.1, reconnect_max_s: float = 5.0,
                 connect_timeout_s: float = 1.0, io_timeout_s: float = 0.25,
                 history_window_s: float = 2.0, history_max_records: int = 2048,
                 on_status_frame: Callable[[ControllerSnapshot, int], None] | None = None):
        if not host:
            raise ValueError("host must not be empty")
        if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
            raise ValueError("port must be in 1..65535")
        if isinstance(max_message_bytes, bool) or not isinstance(max_message_bytes, int) or max_message_bytes <= 0:
            raise ValueError("max_message_bytes must be a positive integer")
        if type(history_max_records) is not int or history_max_records < 1:
            raise ValueError("history_max_records must be a positive integer")
        for name, value in (("reconnect_initial_s", reconnect_initial_s),
                            ("reconnect_max_s", reconnect_max_s),
                            ("connect_timeout_s", connect_timeout_s),
                            ("io_timeout_s", io_timeout_s),
                            ("history_window_s", history_window_s)):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value <= 0):
                raise ValueError(f"{name} must be finite and positive")
        if reconnect_max_s < reconnect_initial_s:
            raise ValueError("reconnect_max_s must be at least reconnect_initial_s")
        self.host = host
        self.port = port
        self.max_message_bytes = max_message_bytes
        self.reconnect_initial_s = float(reconnect_initial_s)
        self.reconnect_max_s = float(reconnect_max_s)
        self.connect_timeout_s = float(connect_timeout_s)
        self.io_timeout_s = float(io_timeout_s)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest: ReceivedMessage | None = None
        self._socket: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._generation = 0
        self._history_window_ns = history_window_s * 1e9
        self._history = deque(maxlen=history_max_records)
        # Optional diagnostic tap: bounded, nonblocking callback on the reader.
        self._on_status_frame = on_status_frame

    @property
    def latest(self) -> ReceivedMessage | None:
        """Return the latest message, without applying an age limit."""
        return self.get_latest()

    def get_latest(self, *, max_age_s: float | None = None) -> ReceivedMessage | None:
        """Return a copied snapshot only while its host receive time is fresh.

        Without an age bound this only guarantees that the connection has not
        been observed closing; a live TCP socket does not prove fresh data.
        """
        if max_age_s is not None and (isinstance(max_age_s, bool) or
                not isinstance(max_age_s, (int, float)) or
                not math.isfinite(max_age_s) or max_age_s <= 0):
            raise ValueError("max_age_s must be finite and positive")
        with self._lock:
            if self._latest is None:
                return None
            age_ns = time.monotonic_ns() - self._latest.received_monotonic_ns
            if max_age_s is not None and not 0 <= age_ns <= max_age_s * 1e9:
                return None
            return ReceivedMessage(copy.deepcopy(self._latest.message),
                                   self._latest.received_monotonic_ns,
                                   self._latest.connection_generation,
                                   self._latest.decoded_monotonic_ns, self._latest.snapshot)

    def get_snapshot(self, *, max_age_s: float):
        """Return a validated version-1 snapshot, or None when unavailable/stale.

        A malformed or unsupported message raises ValueError; it is not a
        valid empty snapshot. Device timestamps remain in the controller clock.
        """
        received = self.get_latest(max_age_s=max_age_s)
        if received is None:
            return None
        if received.snapshot is not None:
            return received.snapshot
        return parse_snapshot(received.message, received.received_monotonic_ns,
                              received.connection_generation)

    def get_snapshot_history(self, *, max_age_s: float):
        """Current-connection history, limited by both requested and retained age."""
        if (isinstance(max_age_s, bool) or not isinstance(max_age_s, (int, float)) or
                not math.isfinite(max_age_s) or max_age_s <= 0):
            raise ValueError("max_age_s must be finite and positive")
        with self._lock:
            now = time.monotonic_ns()
            self._expire_history(now)
            history = tuple(self._history)
        age_limit = min(max_age_s * 1e9, self._history_window_ns)
        return tuple(row for row in history if 0 <= now - row.host_receive_ns <= age_limit)

    def _expire_history(self, now_ns: int) -> None:
        """Evict oldest receive times first. Caller holds the history lock."""
        # Keep the last sequence in memory as a continuity baseline during idle.
        while len(self._history) > 1 and now_ns - self._history[0].host_receive_ns > self._history_window_ns:
            self._history.popleft()

    @property
    def running(self) -> bool:
        thread = self._thread
        return thread is not None and thread.is_alive() and not self._stop.is_set()

    def start(self) -> "ControllerClient":
        """Start the reconnecting reader thread; repeated calls are harmless."""
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return self
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="controller-client", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        """Stop the worker and close its socket to unblock a pending read."""
        self._stop.set()
        with self._lock:
            sock = self._socket
            thread = self._thread
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=max(1.0, self.connect_timeout_s + self.io_timeout_s + 0.5))
            if thread.is_alive():
                raise RuntimeError("controller client worker did not stop before timeout")
        with self._lock:
            if self._thread is thread and (thread is None or not thread.is_alive()):
                self._thread = None
                self._socket = None

    def __enter__(self) -> "ControllerClient":
        return self.start()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def _recv_exact(self, sock: socket.socket, count: int, *, payload: bool = False) -> bytes | None:
        parts = bytearray()
        # The header may be idle indefinitely; once a frame begins, both a
        # fragmented header and a missing payload have a bounded deadline.
        deadline = time.monotonic() + self._FRAME_TIMEOUT_S if payload else None
        while len(parts) < count and not self._stop.is_set():
            remaining = None if deadline is None else deadline - time.monotonic()
            if remaining is not None and remaining <= 0:
                raise TimeoutError("incomplete controller telemetry frame")
            try:
                sock.settimeout(self.io_timeout_s if remaining is None else min(self.io_timeout_s, remaining))
                chunk = sock.recv(count - len(parts))
            except socket.timeout:
                continue
            if not chunk:
                return None
            if deadline is None:
                deadline = time.monotonic() + self._FRAME_TIMEOUT_S
            parts.extend(chunk)
        return bytes(parts) if len(parts) == count else None

    def _read_connection(self, sock: socket.socket, generation: int) -> None:
        init_barriers = {}
        while not self._stop.is_set():
            header = self._recv_exact(sock, 4)
            if header is None:
                return
            (length,) = struct.unpack(">I", header)
            if length == 0 or length > self.max_message_bytes:
                logger.warning("controller frame length %d is invalid (maximum %d)",
                               length, self.max_message_bytes)
                return
            payload = self._recv_exact(sock, length, payload=True)
            if payload is None:
                return
            receive_done = time.monotonic_ns()
            try:
                decoded = json.loads(payload.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                logger.exception("controller sent malformed UTF-8 JSON; reconnecting")
                return
            if not isinstance(decoded, dict):
                logger.warning("controller JSON root must be an object; reconnecting")
                return
            decode_done = time.monotonic_ns()
            received = ReceivedMessage(decoded, receive_done, generation, decode_done)
            try:
                parsed = parse_snapshot(decoded, received.received_monotonic_ns, generation)
                snapshot = replace(parsed, host_parse_ns=time.monotonic_ns())
            except ValueError:
                snapshot = None
            if snapshot is not None:
                for side, value in snapshot.grippers.items():
                    if value is not None and not value.initialized:
                        init_barriers[side] = snapshot.controller_send_ns
                if init_barriers:
                    snapshot = replace(snapshot, gripper_init_barriers=MappingProxyType(dict(init_barriers)))
            if snapshot is not None and self._on_status_frame is not None:
                # Observe before continuity filtering; retain duplicate/conflicting IDs as evidence.
                self._on_status_frame(snapshot, decode_done)
            with self._lock:
                if snapshot is None:
                    if self._history:
                        self._generation += 1
                        generation = self._generation
                        self._history.clear()
                        init_barriers.clear()
                    received = ReceivedMessage(decoded, receive_done, generation, received.decoded_monotonic_ns)
                else:
                    if self._history:
                        previous = self._history[-1]
                        if (snapshot.sequence <= previous.sequence or
                                snapshot.controller_send_ns <= previous.controller_send_ns):
                            return
                    self._history.append(snapshot)
                    self._expire_history(receive_done)
                    received = replace(received, snapshot=snapshot)
                self._latest = received

    def _run(self) -> None:
        delay = self.reconnect_initial_s
        while not self._stop.is_set():
            sock = None
            try:
                sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout_s)
                sock.settimeout(self.io_timeout_s)
                with self._lock:
                    if self._stop.is_set():
                        sock.close()
                        return
                    self._generation += 1
                    generation = self._generation
                    self._socket = sock
                    # A new connection is a new telemetry epoch. Never present
                    # the previous connection's data as current.
                    self._latest = None
                    self._history.clear()
                delay = self.reconnect_initial_s
                self._read_connection(sock, generation)
            except OSError as exc:
                if not self._stop.is_set():
                    logger.info("controller connection unavailable: %s", exc)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
                with self._lock:
                    if self._socket is sock:
                        self._socket = None
                    # Clear stale data immediately on disconnect, including
                    # failures before a replacement connection is established.
                    self._latest = None
                    self._history.clear()
            if not self._stop.is_set():
                self._stop.wait(delay)
                delay = min(self.reconnect_max_s, delay * 2)

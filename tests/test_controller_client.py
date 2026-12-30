import json
import math
import socket
import struct
import threading
import time

from robot_integration.controller_client import ControllerClient


def _frame(value):
    payload = json.dumps(value).encode("utf-8")
    return struct.pack(">I", len(payload)) + payload


def _listener():
    sock = socket.socket()
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("127.0.0.1", 0))
    sock.listen()
    sock.settimeout(2)
    return sock, sock.getsockname()[1]


def _wait_for(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.01)
    return predicate()


def test_history_keeps_more_than_256_original_frames_from_one_connection():
    server, port = _listener()
    client = ControllerClient("127.0.0.1", port).start()
    try:
        with server.accept()[0] as conn:
            for i in range(1, 401):
                conn.sendall(_frame({"version": 1, "type": "status", "sequence": i,
                                     "controller_send_ns": i * 2_000_000,
                                     "arms": {"left": None, "right": None},
                                     "grippers": {"left": None, "right": None}}))
            assert _wait_for(lambda: client.latest is not None and client.latest.message['sequence'] == 400)
            history = client.get_snapshot_history(max_age_s=2)
            assert [row.sequence for row in history] == list(range(1, 401))
            assert {row.connection_generation for row in history} == {1}
    finally:
        client.close()
        server.close()


def test_history_time_and_record_caps_are_independent():
    server, port = _listener()
    client = ControllerClient("127.0.0.1", port,
                              history_window_s=0.15, history_max_records=3).start()
    try:
        with server.accept()[0] as conn:
            for i in range(1, 6):
                conn.sendall(_frame({"version": 1, "type": "status", "sequence": i,
                                     "controller_send_ns": i * 2_000_000,
                                     "arms": {"left": None, "right": None},
                                     "grippers": {"left": None, "right": None}}))
            assert _wait_for(lambda: client.latest is not None and client.latest.message['sequence'] == 5)
            assert [row.sequence for row in client.get_snapshot_history(max_age_s=5)] == [3, 4, 5]
            assert _wait_for(lambda: not client.get_snapshot_history(max_age_s=5))
    finally:
        client.close()
        server.close()


def test_gripper_initialization_boundary_survives_history_eviction():
    server, port = _listener()
    client = ControllerClient('127.0.0.1', port, history_max_records=1).start()
    try:
        with server.accept()[0] as conn:
            def publish(seq, init, stamp):
                grip = dict(position_raw=500, initialization_state=init, grasp_state=0, controller_receive_ns=stamp)
                peer = dict(grip, initialization_state=1, controller_receive_ns=seq*100)
                conn.sendall(_frame(dict(version=1, type='status', sequence=seq, controller_send_ns=seq*100,
                    arms=dict(left=None, right=None), grippers=dict(left=grip, right=peer))))
                assert _wait_for(lambda: client.latest is not None and client.latest.message['sequence'] == seq)
                snapshot = client.get_snapshot(max_age_s=1)
                assert snapshot is not None
                return snapshot
            assert publish(1, 1, 90).gripper_is_usable('left', 500)
            assert not publish(2, 2, 190).gripper_is_usable('left', 500)
            echoed = publish(3, 1, 90)
            assert [x.sequence for x in client.get_snapshot_history(max_age_s=1)] == [3]
            assert not echoed.gripper_is_usable('left', 500) and echoed.gripper_is_usable('right', 500)
            assert publish(4, 1, 399).gripper_is_usable('left', 500)
    finally:
        client.close()
        server.close()


def test_fragmented_frame_is_received_with_host_timestamp():
    server, port = _listener()
    sent = threading.Event()

    def serve():
        conn, _ = server.accept()
        with conn:
            frame = _frame({"sequence": 7, "label": "ok"})
            for piece in (frame[:1], frame[1:3], frame[3:8], frame[8:]):
                conn.sendall(piece)
                time.sleep(.005)
            sent.set()
            time.sleep(.05)
        server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    client = ControllerClient("127.0.0.1", port, io_timeout_s=.05).start()
    try:
        assert sent.wait(1)
        assert _wait_for(lambda: client.latest is not None)
        latest = client.latest
        assert latest.message == {"sequence": 7, "label": "ok"}
        assert latest.received_monotonic_ns > 0
        assert latest.decoded_monotonic_ns >= latest.received_monotonic_ns
        assert latest.connection_generation == 1
    finally:
        client.close()
        thread.join(1)


def test_reconnect_updates_connection_generation():
    server, port = _listener()
    generations_sent = threading.Event()

    def serve():
        first, _ = server.accept()
        with first:
            first.sendall(_frame({"sequence": 1}))
        second, _ = server.accept()
        with second:
            second.sendall(_frame({"sequence": 2}))
            generations_sent.set()
            time.sleep(.05)
        server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    client = ControllerClient("127.0.0.1", port, reconnect_initial_s=.01,
                              reconnect_max_s=.02, io_timeout_s=.05).start()
    try:
        assert generations_sent.wait(2)
        assert _wait_for(lambda: client.latest is not None and client.latest.message["sequence"] == 2)
        assert client.latest.connection_generation == 2
    finally:
        client.close()
        thread.join(1)


def test_close_stops_reader_and_closes_server_connection():
    server, port = _listener()
    disconnected = threading.Event()

    def serve():
        conn, _ = server.accept()
        with conn:
            if conn.recv(1) == b"":
                disconnected.set()
        server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    client = ControllerClient("127.0.0.1", port, io_timeout_s=.05).start()
    assert _wait_for(lambda: client.running)
    client.close()
    assert not client.running
    assert disconnected.wait(1)
    thread.join(1)


def test_latest_returns_deep_copy_and_is_cleared_after_disconnect():
    server, port = _listener()
    sent = threading.Event()
    disconnected = threading.Event()
    release_connection = threading.Event()

    def serve():
        conn, _ = server.accept()
        with conn:
            conn.sendall(_frame({"nested": {"value": 3}}))
            sent.set()
            release_connection.wait(1)
        disconnected.set()
        server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    client = ControllerClient("127.0.0.1", port, reconnect_initial_s=.02,
                              reconnect_max_s=.02, io_timeout_s=.05).start()
    try:
        assert sent.wait(1)
        assert _wait_for(lambda: client.latest is not None)
        snapshot = client.latest
        snapshot.message["nested"]["value"] = 99
        assert client.latest.message["nested"]["value"] == 3
        release_connection.set()
        assert disconnected.wait(1)
        assert _wait_for(lambda: client.latest is None)
    finally:
        release_connection.set()
        client.close()
        thread.join(1)


def test_timing_parameters_must_be_finite():
    for name in ("reconnect_initial_s", "reconnect_max_s", "connect_timeout_s", "io_timeout_s"):
        for value in (math.nan, math.inf, -math.inf):
            try:
                ControllerClient("127.0.0.1", 1234, **{name: value})
            except ValueError:
                pass
            else:
                raise AssertionError(f"{name} accepted {value}")


def test_latest_with_age_bound_expires_while_connection_remains_open():
    server, port = _listener()
    sent = threading.Event()
    stop = threading.Event()

    def serve():
        conn, _ = server.accept()
        with conn:
            conn.sendall(_frame({"type": "status"}))
            sent.set()
            stop.wait(2)
        server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    client = ControllerClient("127.0.0.1", port, io_timeout_s=.05).start()
    try:
        assert sent.wait(1)
        assert _wait_for(lambda: client.get_latest(max_age_s=1) is not None)
        assert _wait_for(lambda: client.get_latest(max_age_s=.01) is None)
        assert client.latest is not None  # still connected; only the age check rejected it
        for value in (0, -1, math.nan, math.inf, True):
            try:
                client.get_latest(max_age_s=value)
            except ValueError:
                pass
            else:
                raise AssertionError(f"accepted invalid max_age_s {value!r}")
    finally:
        stop.set()
        client.close()
        thread.join(1)


def test_close_raises_if_worker_does_not_join():
    client = ControllerClient("127.0.0.1", 1234, connect_timeout_s=.01, io_timeout_s=.01)
    release = threading.Event()
    client._run = lambda: release.wait(1.2)
    client.start()
    try:
        try:
            client.close()
        except RuntimeError as exc:
            assert "did not stop" in str(exc)
        else:
            raise AssertionError("close did not report a worker join timeout")
    finally:
        release.set()
        client._thread.join(1)


def test_incomplete_payload_times_out_and_reconnects():
    server, port = _listener()
    second_sent = threading.Event()
    finish = threading.Event()

    def serve():
        try:
            first, _ = server.accept()
            with first:
                first.sendall(struct.pack('>I', 100))  # header without payload
                first.settimeout(2)
                assert first.recv(1) == b''
            second, _ = server.accept()
            with second:
                second.sendall(_frame({'sequence': 2}))
                second_sent.set()
                finish.wait(2)
        finally:
            server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    client = ControllerClient('127.0.0.1', port, reconnect_initial_s=.01,
                              reconnect_max_s=.02, io_timeout_s=.02)
    client._FRAME_TIMEOUT_S = .1
    client.start()
    try:
        assert second_sent.wait(2)
        assert _wait_for(lambda: client.latest is not None and client.latest.message.get('sequence') == 2)
        assert client.latest.connection_generation == 2
    finally:
        finish.set()
        client.close()
        thread.join(2)

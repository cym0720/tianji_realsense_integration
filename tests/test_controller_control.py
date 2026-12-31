import socket
import threading

import pytest

from robot_integration.controller_client.control import ControllerControlClient, ControlOutcomeUnknown


def server(handler):
    listener = socket.socket()
    listener.bind(("127.0.0.1", 0))
    listener.listen(1)
    def run():
        try:
            conn, _ = listener.accept()
            with conn:
                conn.sendall(b"HELLO test\n")
                handler(conn)
        finally:
            listener.close()
    thread = threading.Thread(target=run)
    thread.start()
    return listener.getsockname()[1], thread


def test_session_exchange_and_order():
    seen = []
    def handler(conn):
        stream = conn.makefile("rwb")
        for status in ("accepted", "accepted", "completed"):
            line = stream.readline().decode().split()
            seen.append(line)
            sequence = "0" if line[0] == "BEGIN" else line[2]
            stream.write(f"RESULT {line[1]} {sequence} {status}\n".encode())
            stream.flush()
    port, thread = server(handler)
    with ControllerControlClient(port=port) as client:
        client.begin_motion("test")
        client.send_joint_target({"A": [0.0] * 7, "B": [0.1] * 7})
        with pytest.raises(RuntimeError, match='empty motion session'):
            client.cancel_before_target()
        client.finish_motion()
    thread.join(2)
    assert not thread.is_alive()
    assert [line[0] for line in seen] == ["BEGIN", "TARGET", "END"]
    assert seen[1][2] == "1" and len(seen[1]) == 17 and seen[2][2] == "2"


def test_disconnect_is_unknown_and_never_retries():
    seen = []
    def handler(conn):
        stream = conn.makefile("rwb")
        seen.append(stream.readline())
        stream.write(b"RESULT test 0 accepted\n"); stream.flush()
        seen.append(stream.readline())
    port, thread = server(handler)
    with ControllerControlClient(port=port) as client:
        client.begin_motion("test")
        with pytest.raises(ControlOutcomeUnknown):
            client.send_joint_target({"A": [0.0] * 7, "B": [0.0] * 7})
    thread.join(2)
    assert len(seen) == 2


@pytest.mark.parametrize('response', [b'completed cancelled_before_target', b'completed', b'accepted', None])
def test_cancel_before_first_target(response):
    seen = []
    def handler(conn):
        with conn.makefile('rb') as stream:
            seen.append(stream.readline())
            conn.sendall(b'RESULT test 0 accepted\n')
            seen.append(stream.readline())
            if response:
                conn.sendall(b'RESULT test 1 ' + response + b'\n')
                assert stream.readline() == b''
    port, thread = server(handler)
    with ControllerControlClient(port=port) as client:
        client.begin_motion()
        if response == b'completed cancelled_before_target':
            client.cancel_before_target()
        else:
            with pytest.raises(ControlOutcomeUnknown): client.cancel_before_target()
    thread.join(2)
    assert not thread.is_alive() and seen == [b'BEGIN test\n', b'CANCEL test 1\n']


def test_invalid_target_does_not_send():
    def handler(conn):
        stream = conn.makefile("rwb")
        stream.readline()
        stream.write(b"RESULT test 0 accepted\n"); stream.flush()
        assert stream.readline() == b""
    port, thread = server(handler)
    with ControllerControlClient(port=port) as client:
        client.begin_motion("test")
        with pytest.raises(ValueError):
            client.send_joint_target({"A": [float("nan")] * 7, "B": [0.] * 7})
    thread.join(2)
    assert not thread.is_alive()


def test_gripper_unavailable_does_not_consume_sequence_or_break_other_side():
    seen = []
    def handler(conn):
        stream = conn.makefile('rwb')
        for response in ('accepted', 'accepted', 'rejected gripper_not_ready', 'accepted', 'completed'):
            parts = stream.readline().decode().split()
            seen.append(parts)
            sequence = '0' if parts[0] == 'BEGIN' else parts[2]
            stream.write(f'RESULT test {sequence} {response}\n'.encode())
            stream.flush()
    port, thread = server(handler)
    with ControllerControlClient(port=port) as client:
        client.begin_motion('test')
        client.send_joint_target({'A': [0.] * 7, 'B': [0.] * 7})
        with pytest.raises(PermissionError, match='gripper_not_ready'):
            client.send_gripper_target('A', 950)
        client.send_gripper_target('B', 970)
        client.finish_motion()
    thread.join(2)
    assert not thread.is_alive()
    assert seen[2] == ['GRIPPER', 'test', '2', 'A', '950']
    assert seen[3] == ['GRIPPER', 'test', '2', 'B', '970']


def test_lost_end_reply_is_unknown_and_end_is_never_replayed():
    seen = []
    def handler(conn):
        with conn.makefile('rb') as stream:
            for seq in range(2):
                seen.append(stream.readline())
                conn.sendall(f'RESULT test {seq} accepted\n'.encode())
            seen.append(stream.readline())
            conn.shutdown(socket.SHUT_WR)
            seen.append(stream.readline())  # client must close without an extra command
    port, thread = server(handler)
    with ControllerControlClient(port=port) as client:
        client.begin_motion('test')
        client.send_joint_target({'A': [0.] * 7, 'B': [0.] * 7})
        with pytest.raises(ControlOutcomeUnknown):
            client.finish_motion()
    thread.join(2)
    assert not thread.is_alive()
    assert [line.split()[0] if line else b'' for line in seen] == [b'BEGIN', b'TARGET', b'END', b'']

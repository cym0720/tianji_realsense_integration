import json
import socket
import struct
import threading

from robot_integration.controller_client.client import ControllerClient
from robot_integration.diagnostics.status_capture import StatusCapture


def test_real_reader_captures_each_decoded_status_without_history_polling(tmp_path):
    capture = StatusCapture(2)
    overflow_seen = threading.Event()

    def tap(snapshot, decode_ns):
        capture.record(snapshot, decode_ns)
        if capture.dropped:
            overflow_seen.set()

    with socket.socket() as server:
        server.bind(('127.0.0.1', 0))
        server.listen(1)
        with ControllerClient('127.0.0.1', server.getsockname()[1],
                              history_max_records=1, on_status_frame=tap):
            conn, _ = server.accept()
            with conn:
                for sequence in (1, 2, 3):
                    body = json.dumps(dict(version=1, type='status', sequence=sequence,
                                           controller_send_ns=sequence * 100,
                                           arms=dict(left=None, right=None),
                                           grippers=dict(left=None, right=None))).encode()
                    conn.sendall(struct.pack('>I', len(body)) + body)
                assert overflow_seen.wait(2)
    path = tmp_path / 'host.jsonl'
    capture.dump(path)
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert capture.dropped == 1
    assert [r['sequence'] for r in rows] == [1, 2]
    assert all(r['generation'] == 1 and r['receive_ns'] <= r['decode_ns'] for r in rows)

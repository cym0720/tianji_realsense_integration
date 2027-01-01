import time
import math
from types import SimpleNamespace
import pytest
from adapters.openrail.motion import MotionSession


class FakeClient:
    instances = []
    def __init__(self, **kwargs):
        self.commands = []
        self.send_times = []
        self.fail = False
        self.__class__.instances.append(self)
    def connect(self): self.commands.append('connect')
    def begin_motion(self): self.commands.append('begin')
    def send_joint_target(self, targets):
        self.send_times.append(time.monotonic())
        self.commands.append(targets)
        if self.fail: raise TimeoutError('unknown outcome')
    def send_gripper_target(self, arm, raw): self.commands.append(('gripper', arm, raw))
    def finish_motion(self): self.commands.append('finish')
    def close(self): self.commands.append('close')


def snapshot():
    arm = SimpleNamespace(positions_rad=(0.,) * 7)
    return SimpleNamespace(arms={'left': arm, 'right': arm})


def test_stream_is_one_session_and_idle_releases():
    session = MotionSession(snapshot, enabled=True, idle_s=.1, client_factory=FakeClient)
    try:
        session.send([0.] * 14)
        session.send([.01] * 14)
        client = FakeClient.instances[-1]
        end = time.monotonic() + 2
        while 'finish' not in client.commands and time.monotonic() < end: time.sleep(.01)
        assert client.commands[:2] == ['connect', 'begin']
        assert client.commands[2]['A'] == (0.,) * 7
        assert client.commands[3]['B'] == (0.,) * 7
        assert all(0 < v < .01 for v in client.commands[4]['B'])
        assert all(b - a >= .035 for a, b in zip(client.send_times, client.send_times[1:]))
        max_step = math.radians(.5) * .1
        assert max(client.commands[4]['B']) <= max_step
        assert client.commands[-1] == 'finish'
    finally: session.close()


def test_disabled_or_distant_target_does_not_connect():
    before = len(FakeClient.instances)
    disabled = MotionSession(snapshot, client_factory=FakeClient)
    with pytest.raises(PermissionError): disabled.send([0.] * 14)
    disabled.close()
    enabled = MotionSession(snapshot, enabled=True, client_factory=FakeClient)
    with pytest.raises(ValueError, match='distance'): enabled.send([1.] * 14)
    enabled.close()
    assert len(FakeClient.instances) == before


def test_field_rolling_allows_large_references_but_checks_actual_output_and_tracking():
    snap = snapshot()
    profile = dict(speed_deg_s=math.degrees(1.), accel_deg_s2=math.degrees(2.),
                   rolling_limits_rad=[(-1.,1.)]*14)
    session = MotionSession(lambda: snap, enabled=True, client_factory=FakeClient,
                            profiles=dict(policy=profile,reset=profile))
    try:
        session.send([.3]*14, rolling=True)
        session.send([.65]*14, rolling=True)
        client = FakeClient.instances[-1]
        assert 0 < client.commands[-1]['A'][0] <= .05
        n = len(client.send_times)
        with pytest.raises(ValueError, match='outside installed limits'):
            session.send([1.1]*14, rolling=True)
        snap.arms['right'].positions_rad = (-.06,)*7
        with pytest.raises(ValueError, match='distance'):
            session.send([.8]*14, rolling=True)
        assert len(client.send_times) == n
    finally:
        session.close()


def test_rolling_reference_is_distinct_from_tracking_error():
    session = MotionSession(snapshot, enabled=True, client_factory=FakeClient)
    try:
        session.send([.03]*14, [1,1], rolling=True)
        session.send([.055]*14, [1,1], rolling=True)
        client = FakeClient.instances[-1]
        assert 0 < client.commands[-1]['A'][0] < .05
        with pytest.raises(ValueError, match='discontinuity'):
            session.send([.2]*14, [1,1], rolling=True)
        session.finish()
        with pytest.raises(ValueError, match='distance'):
            session.send([.055]*14, [1,1], rolling=True)
    finally:
        session.close()


def test_tracking_error_blocks_next_target_even_if_reference_is_close_to_feedback():
    snap = snapshot()
    session = MotionSession(lambda: snap, enabled=True, client_factory=FakeClient)
    try:
        session.send([.02]*14, [1,1], rolling=True)
        client = FakeClient.instances[-1]
        n = len(client.send_times)
        snap.arms['left'].positions_rad = (.06,)*7
        with pytest.raises(ValueError, match='distance'):
            session.send([.025]*14, [1,1], rolling=True)
        assert len(client.send_times)==n
    finally:
        session.close()


def test_planned_points_are_forwarded_without_a_second_shaping_pass():
    profiles = {k: {'speed_deg_s': math.degrees(1.), 'accel_deg_s2': math.degrees(2.)}
                for k in ('policy','reset')}
    session = MotionSession(snapshot, enabled=True, client_factory=FakeClient, profiles=profiles)
    try:
        session.send([.001] * 14, planned=True)
        client = FakeClient.instances[-1]
        assert client.commands[-1]['A'] == (.001,) * 7
        session.finish()
    finally:
        session.close()


def test_planned_point_outside_acceleration_is_not_sent():
    profiles = {k: {'speed_deg_s': math.degrees(1.), 'accel_deg_s2': math.degrees(2.)}
                for k in ('policy','reset')}
    session = MotionSession(snapshot, enabled=True, client_factory=FakeClient, profiles=profiles)
    with pytest.raises(ValueError, match='acceleration'):
        session.send([.01] * 14, planned=True)
    assert len([c for c in FakeClient.instances[-1].commands if isinstance(c, dict)]) == 1
    with pytest.raises(RuntimeError, match='inspect controller'):
        session.close()


def test_grippers_use_same_session_and_are_deduplicated():
    session = MotionSession(snapshot, enabled=True, client_factory=FakeClient)
    try:
        session.send([0.] * 14, [.95, 1.])
        session.send([0.] * 14, [.95, 1.])
        client = FakeClient.instances[-1]
        assert client.commands.count(('gripper', 'A', 950)) == 1
        assert client.commands.count(('gripper', 'B', 1000)) == 1
        assert client.commands.index(('gripper', 'A', 950)) > 2
        with pytest.raises(ValueError): session.send([0.] * 14, [1.1, 0.])
    finally: session.close()


def test_delayed_begin_does_not_burst_or_jump_to_queued_target():
    class SlowBegin(FakeClient):
        def begin_motion(self):
            time.sleep(.2)
            super().begin_motion()

    session = MotionSession(snapshot, enabled=True, client_factory=SlowBegin)
    try:
        session.send([.01] * 14)
        client = SlowBegin.instances[-1]
        assert client.commands[2]['A'] == (0.,) * 7
        assert client.send_times[1] - client.send_times[0] >= .035
        assert max(client.commands[3]['A']) < math.radians(.5) * .1
        session.finish()
    finally:
        session.close()


def test_failed_send_is_not_retried():
    session = MotionSession(snapshot, enabled=True, client_factory=FakeClient)
    session.send([0.] * 14)
    client = FakeClient.instances[-1]
    client.fail = True
    with pytest.raises(TimeoutError): session.send([0.] * 14)
    with pytest.raises(RuntimeError, match='inspect controller'): session.send([0.] * 14)
    with pytest.raises(RuntimeError, match='inspect controller'): session.close()
    assert client.commands.count('begin') == 1
    assert client.commands[-1] == 'close'


def test_manual_target_streams_bounded_steps_and_finishes():
    session = MotionSession(snapshot, enabled=True, client_factory=FakeClient)
    try:
        session.move_to([.001] * 14)
        client = FakeClient.instances[-1]
        assert client.commands[-1] == 'finish'
        assert client.commands[-2]['A'] == (.001,) * 7
        assert len(client.send_times) > 2
    finally:
        session.close()


def test_controller_protocol_with_slow_begin_and_rapid_actions():
    import socket
    import threading
    listener = socket.socket()
    listener.bind(('127.0.0.1', 0))
    listener.listen(1)
    port = listener.getsockname()[1]
    received = []
    failures = []

    def server():
        try:
            conn, _ = listener.accept()
            with conn, conn.makefile('rwb', buffering=0) as stream:
                stream.write(b'HELLO test\n')
                assert stream.readline() == b'BEGIN test\n'
                time.sleep(.2)
                stream.write(b'RESULT test 0 accepted\n')
                prev = None
                while True:
                    parts = stream.readline().decode().split()
                    if not parts: break
                    now = time.monotonic()
                    seq = int(parts[2])
                    if parts[0] == 'END':
                        stream.write(f'RESULT test {seq} completed\n'.encode())
                        break
                    values = tuple(map(float, parts[3:]))
                    assert len(values) == 14
                    if prev is not None:
                        elapsed = now - prev[0]
                        speed = max(abs(a-b) for a,b in zip(values,prev[1])) / elapsed
                        assert elapsed >= .025 and speed < math.radians(2)
                    prev = (now, values)
                    received.append(prev)
                    stream.write(f'RESULT test {seq} accepted\n'.encode())
        except BaseException as exc:
            failures.append(exc)
        finally:
            listener.close()

    worker = threading.Thread(target=server)
    worker.start()
    session = MotionSession(snapshot, enabled=True, port=port)
    try:
        for n in range(5): session.send([n * .001] * 14)
        session.finish()
    finally:
        session.close()
        worker.join(timeout=3)
    assert not worker.is_alive()
    assert not failures
    assert len(received) == 6  # One feedback anchor, followed by five commands.

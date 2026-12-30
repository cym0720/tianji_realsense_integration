"""X5 offline: real client framing, synthetic read-only publisher/clock/camera inputs."""
import json
import socket
import struct
import time
from types import SimpleNamespace

import numpy as np

from robot_integration.camera.buffer import FrameBuffer
from robot_integration.camera.synchronizer import FrameSynchronizer
from robot_integration.controller_client import ControllerClient
from robot_integration.information.camera import Frame
from robot_integration.information.whole_body_sync import WholeBodySynchronizer
from robot_integration.timing.clock_alignment import ClockExchange
from robot_integration.timing.frame_alignment import FrameEvent, compare_frame_epochs
from robot_integration.timing.live_clock import ClockMonitor, LiveClock
from robot_integration.timing.quality import ClockQuality


def wait_for(predicate):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        result = predicate()
        if result:
            return result
        time.sleep(.001)
    raise AssertionError('loopback condition did not complete')


def send_frame(peer, sequence, stamp, left, right, grip, *, split=False):
    def arm(serial, ns):
        return dict(positions_rad=[0.] * 7, velocities_rad_s=[0.] * 7,
                    frame_serial=serial, mode=0, error_code=0, controller_receive_ns=ns)
    gripper = dict(position_raw=500, initialization_state=1, grasp_state=1,
                   controller_receive_ns=grip)
    body = json.dumps(dict(version=1, type='status', sequence=sequence, controller_send_ns=stamp,
                           arms=dict(left=arm(*left), right=arm(*right)),
                           grippers=dict(left=gripper, right=gripper))).encode()
    frame = struct.pack('>I', len(body)) + body
    if split:
        peer.sendall(frame[:12])
        return frame[12:]
    peer.sendall(frame)


def test_x5_delayed_payload_gap_stale_clock_and_nonreference_reconnect():
    ms = 1_000_000
    offset = 100 * ms
    live = LiveClock(min_samples=3, min_span_ns=5 * ms, max_age_ns=200 * ms)
    quality = ClockQuality(ready_count=1, stale_ns=50 * ms)
    monitor = ClockMonitor(None, tracker=live, quality=quality)  # no SSH worker started

    def seed_clock(anchor):
        quality.connected()
        for t in (anchor - 20 * ms, anchor - 10 * ms, anchor):
            exchange = ClockExchange(t - 1000, t - offset, t - offset, t + 1000)
            live.add(exchange)
            quality.observe(t + 1000, exchange.network_rtt_ns, live.estimate(t + 1000))

    names = ('head', 'left', 'right')
    buffers = {name: FrameBuffer(4) for name in names}
    matcher = FrameSynchronizer(buffers, 'head', max_age_ms=200, max_skew_ms=30)
    now = 0
    def latest_frameset():
        reference = buffers['head'].latest()
        assert isinstance(reference, Frame)
        return matcher.match(reference, now)

    camera = SimpleNamespace(latest_frameset=latest_frameset)
    pixels = np.zeros((1, 1, 3))

    def put(name, count, t, generation=1):
        buffers[name].push(Frame(name, pixels, count, float(count), 'hardware_clock', t, generation))

    with socket.socket() as listener:
        listener.bind(('127.0.0.1', 0))
        listener.listen(1)
        listener.settimeout(2)
        with ControllerClient('127.0.0.1', listener.getsockname()[1], io_timeout_s=.025) as client:
            peer, _ = listener.accept()
            with peer:
                t = time.monotonic_ns()
                seed_clock(t - 2 * ms)
                source = t - offset
                for name in names:
                    put(name, 1, t)
                sync = WholeBodySynchronizer(client, camera, monitor, cameras=names,
                                             max_age_ns=200 * ms, max_skew_ns=150 * ms)
                partial = send_frame(peer, 1, source, (10, source), (100, source), source, split=True)
                assert partial is not None
                assert client.latest is None
                peer.sendall(partial)
                first = wait_for(lambda: client.get_snapshot(max_age_s=1))
                now = max(first.host_receive_ns, t)
                initial = sync.sample(now_ns=now).observation
                assert initial is not None and not any(p.reused for p in initial.timing.values())

                # Synthetic producer skips 2; transport does not manufacture it.
                # Clock evaluation uses explicit monotonic timestamps, not sleeps.
                outage = t + 60 * ms
                put('head', 2, outage)
                put('left', 2, outage)
                put('right', 2, outage)
                now = max(outage, time.monotonic_ns())
                assert sync.sample(now_ns=now).reasons == ('clock_not_ready_or_stale',)

                recovery = max(t + 70 * ms, time.monotonic_ns())
                seed_clock(recovery - 2 * ms)
                put('head', 3, recovery)
                put('left', 3, recovery)
                put('right', 3, recovery)  # eligible by time, but old camera epoch
                put('right', 1, recovery + 40 * ms, generation=2)
                now = recovery + ms
                assert sync.sample(now_ns=now).reasons == ('camera_frameset_missing',)

                recovery += 40 * ms
                seed_clock(recovery - 2 * ms)
                put('head', 4, recovery)
                put('left', 4, recovery)
                src_new = recovery - offset
                # This is a real socket receive timestamp, not the scripted
                # synchronizer clock. Do not send a future controller snapshot.
                time.sleep(max(0, recovery - time.monotonic_ns()) / 1e9)
                send_frame(peer, 3, src_new, (11, src_new), (100, source), src_new)
                second = wait_for(lambda: next((row for row in client.get_snapshot_history(max_age_s=1)
                                                if row.sequence == 3), None))
                now = max(second.host_receive_ns, recovery)
                recovery_result = sync.sample(now_ns=now)
                recovered = recovery_result.observation
                assert recovered is not None, recovery_result.reasons
                assert recovered.timing['camera.right'].generation == 2
                assert recovered.timing['camera.right'].frame_number == 1
                assert not recovered.timing['arm.left'].reused
                assert recovered.timing['arm.right'].reused  # left only advanced

                history = client.get_snapshot_history(max_age_s=1)
                assert [row.sequence for row in history] == [1, 3]
                epoch = ('loopback_fixture', first.connection_generation)
                estimate = live.estimate(now)
                assert estimate is not None
                result = compare_frame_epochs(
                    [FrameEvent(epoch, row.sequence, row.controller_send_ns) for row in history],
                    [FrameEvent(epoch, row.sequence, row.host_receive_ns) for row in history],
                    {epoch: estimate.mapping},
                )[epoch]
                assert result.matched == 2 and result.jitter_ns is None
                print('X5 loopback sequences=1,3 jitter_across_gap=none clock=stale_then_ready '
                      'camera.right=epoch2 arm.left=new arm.right=reused')

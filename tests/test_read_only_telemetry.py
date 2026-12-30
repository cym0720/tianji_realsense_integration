"""Exercise the actual client, cache and Rig with a local status publisher only."""
import json
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

from robot_integration.diagnostics.telemetry import wait_status

from robot_integration.information.observation import ObservationSampler
from robot_integration.rig import Rig

ROOT = Path(__file__).resolve().parents[1]


def _packet(right_age_ns=0):
    now = 2_000_000_000
    arm = dict(positions_rad=[0.] * 7, velocities_rad_s=[0.] * 7, frame_serial=7,
               mode=0, error_code=0, controller_receive_ns=now)
    grip = dict(position_raw=900, initialization_state=1, grasp_state=1, controller_receive_ns=now)
    data = dict(version=1, type='status', sequence=1, controller_send_ns=now,
                arms={'left': arm, 'right': dict(arm, controller_receive_ns=now-right_age_ns)},
                grippers={'left': grip, 'right': dict(grip, position_raw=800)})
    body = json.dumps(data).encode()
    return struct.pack('>I', len(body)) + body


@pytest.mark.parametrize('arms', [('A', 'B'), ('B',)])
def test_telemetry_no_writes_or_stop(arms):
    with socket.create_server(('127.0.0.1', 0)) as server:
        server.settimeout(2)
        with Rig.from_controller(*server.getsockname(), arms=arms) as rig:
            conn, _ = server.accept()
            with conn:
                conn.sendall(_packet())
                status = wait_status(rig, 1, arms=arms)
                assert status.read_only and tuple(status.arms) == arms
                assert status.grippers['left'].position_raw == 900
                assert status.grippers['right'].position_raw == 800
                with pytest.raises(PermissionError):
                    rig.stop()
                conn.settimeout(.05)
                with pytest.raises(socket.timeout):
                    conn.recv(1)
        assert not rig.robot.client.running


def test_stale_arm_does_not_block_gripper_only_view_or_pass_full_check():
    with socket.create_server(('127.0.0.1', 0)) as server:
        server.settimeout(2)
        with Rig.from_controller(*server.getsockname()) as rig:
            conn, _ = server.accept()
            with conn:
                conn.sendall(_packet(right_age_ns=1_500_000_000))
                status = wait_status(rig, 1, arms=())
                assert set(status.arms) == {'A'}
                with pytest.raises(TimeoutError, match='arm.B'):
                    wait_status(rig, .05)


@pytest.mark.parametrize('observation', [False, True])
def test_reconnect_mid_read_discards_bundle(monkeypatch, observation):
    with socket.create_server(('127.0.0.1', 0)) as server:
        server.settimeout(2)
        with Rig.from_controller(*server.getsockname(), max_age_s=3) as rig:
            first, _ = server.accept()
            with first:
                first.sendall(_packet())
                initial = wait_status(rig, 1)
                read = rig.grippers['left'].read_state
                sockets = []

                def reconnect_after_read():
                    value = read()
                    first.close()
                    second, _ = server.accept()
                    sockets.append(second)
                    second.sendall(_packet())
                    deadline = time.monotonic() + 1
                    while time.monotonic() < deadline:
                        health = rig.robot.get_health()
                        if health['connected'] and health['generation'] != initial.health['generation']:
                            return value
                        time.sleep(.01)
                    raise TimeoutError('reconnect did not complete')

                monkeypatch.setattr(rig.grippers['left'], 'read_state', reconnect_after_read)
                frame = SimpleNamespace(reference='ref', frames={'ref': SimpleNamespace(
                    received_monotonic_ns=initial.timestamp_ns)})
                cameras = SimpleNamespace(latest_frameset=lambda: frame)
                sampler = ObservationSampler(rig.robot, rig.grippers, cameras, max_skew_s=3)
                try:
                    if observation:
                        assert sampler.sample() is None
                    else:
                        status = rig.get_whole_body_status()
                        assert not status.arms and not status.grippers and 'status_error' in status.health
                    monkeypatch.setattr(rig.grippers['left'], 'read_state', read)
                    assert wait_status(rig, 1).health['generation'] != initial.health['generation']
                    if observation:
                        assert sampler.sample() is not None
                finally:
                    for sock in sockets:
                        sock.close()


def test_latest_fault_not_hidden_by_old_cache_within_same_connection():
    from robot_integration.controller_client.adapter import RemoteRobot
    from robot_integration.information.controller import parse_snapshot
    from robot_integration.information.robot import ArmState

    now = time.monotonic_ns()
    robot = RemoteRobot('127.0.0.1', 5761)
    robot._generation = 1
    robot._history['A'].append(ArmState('A', (0.,) * 7, (0.,) * 7, 7, 1, 0, now))
    data = json.loads(_packet()[4:])
    data['arms']['left'].update(frame_serial=8, mode=100, error_code=6)
    current = parse_snapshot(data, now, 1)
    robot.client = SimpleNamespace(get_snapshot=lambda **kwargs: current)
    state = robot.get_state('A')
    assert (state.frame_serial, state.mode, state.error_code) == (8, 100, 6)
    assert robot.get_state('B').error_code == 0


@pytest.mark.parametrize('argv', [
    ['tools/rig.py', '--robot-config', 'missing', 'move'],
    ['tools/rig.py', '--robot-config', 'missing', 'init-grippers'],
    ['tools/rig.py', '--robot-config', 'missing', 'stop'],
    ['tools/rig.py', '--robot-config', 'missing', '--writable', 'status'],
    ['tools/check_observation.py', '--config', 'missing', '--exercise'],
    ['-m', 'robot_integration.body.tianji.diagnostics', '--config', 'missing', '--sdk'],
    ['-m', 'robot_integration.body.tianji.pose_runner', '--poses', 'missing', '--execute'],
    ['-m', 'robot_integration.body.tianji.joint_exercise', '--config', 'missing', '--execute'],
])
def test_retired_cli_rejected_before_config_or_connection(argv):
    run = subprocess.run([sys.executable, *argv], cwd=ROOT, capture_output=True, text=True, timeout=10)
    assert run.returncode == 2 and 'no command sent' in run.stderr.lower(), run.stderr

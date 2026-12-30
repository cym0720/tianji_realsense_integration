import copy
import math
import pytest
from robot_integration.information.controller import parse_snapshot


def message():
    arm = dict(positions_rad=[0.] * 7, velocities_rad_s=[0.] * 7, frame_serial=7,
               mode=0, error_code=0, controller_receive_ns=90)
    grip = dict(position_raw=1000, initialization_state=1, grasp_state=1, controller_receive_ns=95)
    return dict(version=1, type='status', sequence=1, controller_send_ns=100,
                arms={'left': arm, 'right': None}, grippers={'left': grip, 'right': None})


def test_partial_snapshot_preserves_clock_domains_and_is_immutable():
    data = message()
    result = parse_snapshot(data, 200, 2)
    assert result.arms['left'].controller_receive_ns == 90
    assert result.host_receive_ns == 200 and result.connection_generation == 2
    assert result.arms['right'] is None and result.grippers['right'] is None
    assert result.device_is_fresh('arms', 'left', 10)
    assert not result.device_is_fresh('arms', 'left', 9)
    assert not result.device_is_fresh('grippers', 'right', 10)
    data['arms']['left']['positions_rad'][0] = 9
    assert result.arms['left'].positions_rad[0] == 0
    with pytest.raises(TypeError): result.arms['right'] = None


@pytest.mark.parametrize('path,value', [
    (('version',), True), (('arms', 'left', 'positions_rad'), [math.nan] * 7),
    (('arms', 'left', 'velocities_rad_s'), [0] * 6),
    (('grippers', 'left', 'position_raw'), 1001),
    (('grippers', 'left', 'controller_receive_ns'), 101),
])
def test_invalid_snapshot_is_rejected(path, value):
    data = copy.deepcopy(message())
    current = data
    for key in path[:-1]: current = current[key]
    current[path[-1]] = value
    with pytest.raises(ValueError): parse_snapshot(data, 200, 1)


@pytest.mark.parametrize('invalid', [-1, 1_000_000])
def test_invalid_arm_serial_does_not_hide_healthy_peer(invalid):
    data = message()
    data['arms']['right'] = copy.deepcopy(data['arms']['left'])
    data['arms']['left']['frame_serial'] = invalid
    for serial in (999_999, 0):
        data['arms']['right']['frame_serial'] = serial
        snap = parse_snapshot(data, 200, 1)
        assert snap.arms['left'] is None and not snap.device_is_fresh('arms', 'left', 100)
        assert snap.arms['right'].frame_serial == serial


def test_client_snapshot_applies_age_and_schema_validation():
    import time
    from robot_integration.controller_client import ControllerClient, ReceivedMessage
    client = ControllerClient('127.0.0.1', 1234)
    client._latest = ReceivedMessage(message(), time.monotonic_ns(), 1)
    assert client.get_snapshot(max_age_s=1).arms['left'].frame_serial == 7
    client._latest = ReceivedMessage(message(), 0, 1)
    assert client.get_snapshot(max_age_s=1) is None
    client._latest = ReceivedMessage({'version': 9}, time.monotonic_ns(), 1)
    with pytest.raises(ValueError): client.get_snapshot(max_age_s=1)


def test_cpp_encoder_matches_python_snapshot_contract(tmp_path):
    import json
    import shutil
    import subprocess
    from pathlib import Path

    compiler = shutil.which('g++')
    if compiler is None:
        pytest.skip('g++ is not available')
    root = Path(__file__).resolve().parents[1]
    executable = tmp_path / 'snapshot-test'
    subprocess.run([compiler, '-std=c++11', '-I', str(root / 'controller/include/telemetry'),
                    str(root / 'controller/src/telemetry/telemetry_snapshot.cpp'),
                    str(root / 'tests/test_telemetry_snapshot.cpp'), '-o', str(executable)],
                   check=True, timeout=20)
    output = subprocess.run([str(executable)], check=True, capture_output=True, text=True, timeout=5)
    snapshot = parse_snapshot(json.loads(output.stdout), 200, 1)
    assert snapshot.sequence == 5 and snapshot.arms['left'].positions_rad[0] == .5
    assert snapshot.arms['right'] is None and snapshot.grippers['left'] is None
    assert snapshot.grippers['right'].position_raw == 1000

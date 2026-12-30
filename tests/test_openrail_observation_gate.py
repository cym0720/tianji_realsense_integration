import numpy as np
import pytest

from adapters.openrail.check_observation import check, main


EXPECTED = {f'cam.{role}': (2, 3, 3) for role in ('head', 'hand_left', 'hand_right')}


def observation(stamp):
    return {**{key: np.zeros(shape, dtype=np.uint8) for key, shape in EXPECTED.items()},
            'obs.state': np.zeros(16), 'obs.velocity': np.zeros(14), 'ref_timestamp': stamp}


class Proxy:
    def __init__(self, *observations):
        self.rows = iter(observations)

    def retrieve_observation(self):
        return next(self.rows, None)


def test_whole_body_smoke_does_not_sign_performance_or_motion():
    result = check(Proxy(None, observation(1), observation(2)), EXPECTED,
                   samples=2, timeout=1, pause=lambda _: None)
    assert result['smoke_passed'] and result['samples'] == 2
    assert not result['performance_accepted'] and not result['motion_tested']


def test_state_only_fallback_fails():
    with pytest.raises(ValueError, match='missing camera'):
        check(Proxy({'obs.state': np.zeros(16)}), EXPECTED, samples=1, timeout=1)


def test_repeated_timestamp_fails():
    with pytest.raises(ValueError, match='non-advancing'):
        check(Proxy(observation(1), observation(1)), EXPECTED, samples=2, timeout=1)


def test_wrong_camera_format_fails():
    row = observation(1)
    row['cam.head'] = row['cam.head'].astype(np.float32)
    with pytest.raises(ValueError, match='cam.head'):
        check(Proxy(row), EXPECTED, samples=1, timeout=1)


def test_no_observations_times_out():
    ticks = iter([0, 0, 2])
    with pytest.raises(TimeoutError, match='0/1'):
        check(Proxy(), EXPECTED, samples=1, timeout=1, now=lambda: next(ticks), pause=lambda _: None)


def test_cli_requires_exclusive_device_confirmation():
    with pytest.raises(SystemExit) as error:
        main(['--camera-config', 'unused.yaml'])
    assert error.value.code == 2

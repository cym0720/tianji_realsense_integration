from types import SimpleNamespace

import pytest

from robot_integration.body.tianji.timed_runner import run_timed_trajectory


class FakeClock:
    def __init__(self):
        self.now = 20.0
        self.sleeps = []

    def __call__(self):
        return self.now

    def sleep(self, duration):
        self.sleeps.append(duration)
        self.now += duration


class FakeDriver:
    def __init__(self, clock):
        self.clock = clock
        self.calls = []
        self.positions = {arm: (0.0,) * 7 for arm in ("A", "B")}
        self.mode = 1
        self.error = 0
        self.timestamp = None
        self.send_error = None
        self.on_send = None

    def get_state(self, arm):
        stamp = int(self.clock.now * 1e9) if self.timestamp is None else self.timestamp
        return SimpleNamespace(positions_rad=self.positions[arm], mode=self.mode,
                               error_code=self.error, received_monotonic_ns=stamp)

    def send_joint_targets(self, batch):
        self.calls.append((self.clock.now, batch))
        if self.send_error:
            raise self.send_error
        self.positions.update(batch)
        if self.on_send:
            self.on_send()


def setup(times=(2.0, 2.2), goals=None):
    clock = FakeClock()
    driver = FakeDriver(clock)
    goals = goals or {"A": [(0.01 * (i + 1),) * 7 for i in range(len(times))]}
    initial = {arm: (0.0,) * 7 for arm in goals}
    limits = {arm: ((-1.0, 1.0),) * 7 for arm in goals}
    args = (driver, times, goals, initial, limits)
    kwargs = dict(max_delay_s=0.05, max_tracking_error_rad=0.1,
                  max_state_age_s=0.2, clock=clock, sleep=clock.sleep)
    return clock, driver, args, kwargs


def test_absolute_deadlines_preserve_intervals_and_normalize_first_time():
    clock, driver, args, kwargs = setup((7.0, 7.25, 8.0), {"A": [(0.01,) * 7] * 3})
    assert run_timed_trajectory(*args, **kwargs) == 3
    assert [t for t, _ in driver.calls] == pytest.approx([20.0, 20.25, 21.0])
    assert clock.sleeps == pytest.approx([0.25, 0.75])


def test_rejects_limit_and_allows_more_than_ten_degrees():
    clock, driver, args, kwargs = setup(goals={"A": [(0.2,) * 7, (0.0,) * 7]})
    kwargs["max_tracking_error_rad"] = 0.3
    assert run_timed_trajectory(*args, **kwargs) == 2
    assert len(driver.calls) == 2
    clock, driver, args, kwargs = setup(goals={"A": [(1.1,) * 7, (0.0,) * 7]})
    with pytest.raises(ValueError, match="joint limits"):
        run_timed_trajectory(*args, **kwargs)
    assert not driver.calls


def test_rejects_missing_arm_and_bad_shape():
    clock, driver, args, kwargs = setup(goals={"A": [(0.01,) * 7], "B": [(0.01,) * 7]})
    args = (driver, (0.0,), {"A": [(0.01,) * 7]}, {"A": (0.0,) * 7, "B": (0.0,) * 7},
            {"A": ((-1, 1),) * 7, "B": ((-1, 1),) * 7})
    with pytest.raises(ValueError, match="matching A/B"):
        run_timed_trajectory(*args, **kwargs)
    clock, driver, args, kwargs = setup(times=(0.0,), goals={"A": [(0.01,) * 6]})
    with pytest.raises(ValueError, match="seven joints"):
        run_timed_trajectory(*args, **kwargs)


@pytest.mark.parametrize("fault", ["stale", "error", "mode"])
def test_state_freshness_error_and_mode_are_checked_before_send(fault):
    clock, driver, args, kwargs = setup(times=(0.0,))
    if fault == "stale":
        driver.timestamp = int((clock.now - 1) * 1e9)
        error = TimeoutError
    elif fault == "error":
        driver.error = 3
        error = RuntimeError
    else:
        driver.mode = 2
        error = RuntimeError
    with pytest.raises(error):
        run_timed_trajectory(*args, **kwargs)
    assert not driver.calls


def test_late_deadline_aborts_instead_of_sending_stale_point():
    clock, driver, args, kwargs = setup(times=(0.0, 0.1, 0.2))
    driver.on_send = lambda: setattr(clock, "now", clock.now + 0.2)
    with pytest.raises(TimeoutError, match="missed"):
        run_timed_trajectory(*args, **kwargs)
    assert len(driver.calls) == 1


def test_tracking_and_absolute_initial_feedback_limits():
    clock, driver, args, kwargs = setup(times=(0.0, 0.1))
    driver.on_send = lambda: setattr(driver, "positions", {"A": (0.2,) * 7})
    with pytest.raises(ValueError, match="tracking error"):
        run_timed_trajectory(*args, **kwargs)
    assert len(driver.calls) == 1

    clock, driver, args, kwargs = setup(times=(0.0,))
    driver.positions["A"] = (1.2,) * 7
    kwargs["max_tracking_error_rad"] = 2.0
    with pytest.raises(ValueError, match="feedback exceeds joint limits"):
        run_timed_trajectory(*args, **kwargs)
    assert not driver.calls


def test_send_exception_propagates():
    clock, driver, args, kwargs = setup(times=(0.0,))
    driver.send_error = OSError("write failed")
    with pytest.raises(OSError, match="write failed"):
        run_timed_trajectory(*args, **kwargs)
    assert len(driver.calls) == 1


def test_feedback_check_that_overruns_deadline_does_not_send():
    clock, driver, args, kwargs = setup(times=(0.0,))
    original_get_state = driver.get_state

    def delayed_get_state(arm):
        clock.now += 0.06
        return original_get_state(arm)

    driver.get_state = delayed_get_state
    with pytest.raises(TimeoutError, match="during feedback checks"):
        run_timed_trajectory(*args, **kwargs)
    assert not driver.calls


def test_delayed_point_does_not_compress_the_next_interval():
    clock, driver, args, kwargs = setup((0.0, 0.1, 0.2))
    real_sleep = clock.sleep
    delayed = [False]
    def sleep_once_late(duration):
        real_sleep(duration)
        if not delayed[0]:
            clock.now += .04
            delayed[0] = True
    kwargs["sleep"] = sleep_once_late
    assert run_timed_trajectory(*args, **kwargs) == 3
    assert [t for t, _ in driver.calls] == pytest.approx([20.0, 20.14, 20.24])

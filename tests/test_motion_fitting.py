import numpy as np
import pytest

from robot_integration.motion.fitting import fit_polynomial


def test_recovers_multidimensional_quadratic_and_time_derivatives():
    times = np.linspace(10.0, 14.0, 9)
    positions = np.column_stack((2 * times**2 - 3 * times + 1, -times**2 + 4 * times - 2))
    query = np.array([10.0, 11.5, 14.0])

    fitted, velocity, acceleration = fit_polynomial(times, positions, query, degree=2)

    expected = np.column_stack((2 * query**2 - 3 * query + 1, -query**2 + 4 * query - 2))
    expected_velocity = np.column_stack((4 * query - 3, -2 * query + 4))
    expected_acceleration = np.tile([4.0, -2.0], (query.size, 1))
    np.testing.assert_allclose(fitted, expected, atol=1e-10)
    np.testing.assert_allclose(velocity, expected_velocity, atol=1e-10)
    np.testing.assert_allclose(acceleration, expected_acceleration, atol=1e-10)


def test_centering_and_scaling_handles_large_time_origin():
    times = 1e9 + np.linspace(0.0, 0.02, 7)
    relative = times - 1e9
    positions = np.column_stack((3 * relative**2 + 2 * relative + 5, -4 * relative + 1))
    query = 1e9 + np.array([0.0, 0.007, 0.02])
    q = query - 1e9

    fitted, velocity, acceleration = fit_polynomial(times, positions, query, degree=2)

    np.testing.assert_allclose(fitted[:, 0], 3 * q**2 + 2 * q + 5, atol=2e-7)
    np.testing.assert_allclose(fitted[:, 1], -4 * q + 1, atol=2e-7)
    np.testing.assert_allclose(velocity, np.column_stack((6 * q + 2, np.full(3, -4.0))), atol=2e-6)
    np.testing.assert_allclose(acceleration, np.tile([6.0, 0.0], (3, 1)), atol=2e-4)


def test_degree_zero_returns_constant_fit_and_zero_derivatives():
    times = np.array([2.0, 3.0, 5.0])
    values = np.array([[0.0, 2.0], [2.0, 4.0], [4.0, 6.0]])
    fitted, velocity, acceleration = fit_polynomial(times, values, np.array([2.0, 4.0, 5.0]), degree=0)
    np.testing.assert_allclose(fitted, np.tile([2.0, 4.0], (3, 1)))
    np.testing.assert_array_equal(velocity, np.zeros((3, 2)))
    np.testing.assert_array_equal(acceleration, np.zeros((3, 2)))


@pytest.mark.parametrize(
    "times,positions,query,degree",
    [
        ([0, 1, 1], [[0], [1], [2]], [0], 1),
        ([0, np.inf], [[0], [1]], [0], 1),
        ([0, 1], [[0], [np.nan]], [0], 1),
        ([0, 1], [[0], [1]], [1.01], 1),
        ([0, 1], [[0], [1]], [0], 2),
        ([0], [[1]], [0], 1),
    ],
)
def test_rejects_invalid_or_degenerate_inputs(times, positions, query, degree):
    with pytest.raises(ValueError):
        fit_polynomial(times, positions, query, degree=degree)


def test_rejects_non_integer_degree():
    with pytest.raises(ValueError):
        fit_polynomial([0, 1], [[0], [1]], [0], degree=1.5)
    with pytest.raises(ValueError):
        fit_polynomial([0, 1], [[0], [1]], [0], degree=True)


def test_fitting_can_overshoot_input_and_does_not_silently_clip():
    fitted, _, _ = fit_polynomial([0, 1, 2], [[0], [1], [1]], [1.5], degree=2)
    assert fitted[0, 0] > 1.0

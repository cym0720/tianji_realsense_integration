import numpy as np
import pytest

from robot_integration.motion import smoothstep_interpolate


def test_smoothstep_includes_exact_endpoints_and_expected_times():
    times, points = smoothstep_interpolate([1.0, -2.0], [5.0, 6.0], 1.0, 4)

    np.testing.assert_allclose(times, [0.0, 0.25, 0.5, 0.75, 1.0])
    np.testing.assert_array_equal(points[0], [1.0, -2.0])
    np.testing.assert_array_equal(points[-1], [5.0, 6.0])
    assert points.shape == (5, 2)


@pytest.mark.parametrize(
    ("start", "end", "shape"),
    [
        (np.array([1.0, 2.0]), np.array([3.0, 4.0]), (5, 2)),
        (np.array([[1.0, 2.0], [3.0, 4.0]]),
         np.array([[5.0, 6.0], [7.0, 8.0]]), (5, 2, 2)),
    ],
)
def test_vector_and_matrix_shapes_are_preserved(start, end, shape):
    _, points = smoothstep_interpolate(start, end, 1.0, 4)

    assert points.shape == shape
    np.testing.assert_array_equal(points[0], start)
    np.testing.assert_array_equal(points[-1], end)


def test_endpoint_secant_velocities_approach_zero_at_higher_sampling_rate():
    start = np.array([0.0])
    end = np.array([1.0])
    _, coarse = smoothstep_interpolate(start, end, 1.0, 20)
    _, fine = smoothstep_interpolate(start, end, 1.0, 200)

    coarse_endpoint_speed = (coarse[1, 0] - coarse[0, 0]) * 20
    fine_endpoint_speed = (fine[1, 0] - fine[0, 0]) * 200
    assert fine_endpoint_speed < coarse_endpoint_speed
    assert fine_endpoint_speed < 0.02
    np.testing.assert_allclose(
        (fine[-1, 0] - fine[-2, 0]) * 200,
        fine_endpoint_speed,
        rtol=1e-10,
    )


@pytest.mark.parametrize(
    ("start", "end", "duration", "fps"),
    [
        ([0.0], [1.0, 2.0], 1.0, 30),
        ([0.0], [1.0], 0.0, 30),
        ([0.0], [1.0], float("inf"), 30),
        ([0.0], [1.0], 1.0, 0),
        ([0.0], [1.0], 1.0, 30.5),
        ([0.0], [float("nan")], 1.0, 30),
        ([0.0], [float("inf")], 1.0, 30),
        ([0.0], ["1.0"], 1.0, 30),
        ([0.0], [1.0 + 0.0j], 1.0, 30),
    ],
)
def test_invalid_inputs_raise_value_error(start, end, duration, fps):
    with pytest.raises(ValueError):
        smoothstep_interpolate(start, end, duration, fps)


def test_rejects_requests_over_sample_and_memory_limits():
    with pytest.raises(ValueError, match="sample limit"):
        smoothstep_interpolate([0.0], [1.0], 1_000_000.0, 2)

    # Point count is allowed, but this many dimensions exceed the output cap.
    with pytest.raises(ValueError, match="memory limit"):
        smoothstep_interpolate(
            np.zeros(20_000_000), np.ones(20_000_000), 1.0, 1
        )

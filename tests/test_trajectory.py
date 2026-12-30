import json

import numpy as np
import pytest

from robot_integration.body.tianji.trajectory import (
    JointTrajectory,
    load_manual_trajectory,
    plan_return_to_start,
    measure_excursion,
)


ACTUATORS = [f"a{i}_{side}" for side in ("L", "R") for i in range(1, 8)]


def write_sample(directory, *, times=None, commands=None, meta_overrides=None):
    directory.mkdir(parents=True, exist_ok=True)
    meta = {"schema": "marvin-manual-v1", "arms": ["L", "R"],
            "actuators": ACTUATORS, "name": "synthetic"}
    meta.update(meta_overrides or {})
    (directory / "meta.json").write_text(json.dumps(meta), encoding="utf-8")
    if times is None:
        times = np.array([1.0, 1.5, 2.5, 4.0])
    if commands is None:
        commands = np.arange(48, dtype=float).reshape(3, 16) / 100.0
    np.savez(directory / "trajectory.npz", time=times, ctrl=commands)
    return directory


def test_load_manual_trajectory_uses_applied_control_samples(tmp_path):
    commands = np.arange(48, dtype=float).reshape(3, 16) / 100.0
    trajectory = load_manual_trajectory(write_sample(tmp_path / "recording", commands=commands))

    assert trajectory.name == "synthetic"
    np.testing.assert_array_equal(trajectory.times_s, [1.5, 2.5, 4.0])
    np.testing.assert_array_equal(trajectory.positions_rad, commands[:, :14].reshape(3, 2, 7))


@pytest.mark.parametrize("times,commands", [
    ([0, 1], np.zeros((2, 16))),          # N+1 times
    ([0, 1, 1], np.zeros((2, 16))),       # strictly increasing
    ([0, 1, 2], np.zeros((2, 15))),       # 16 control fields
    ([0, 1, 2], np.zeros((0, 16))),       # nonempty samples
])
def test_load_rejects_invalid_sample_shapes_or_times(tmp_path, times, commands):
    write_sample(tmp_path / "bad", times=np.asarray(times, float), commands=commands)
    with pytest.raises(ValueError):
        load_manual_trajectory(tmp_path / "bad")


def test_load_rejects_nonfinite_commands_and_wrong_actuator_order(tmp_path):
    bad_commands = np.zeros((3, 16))
    bad_commands[1, 3] = np.nan
    write_sample(tmp_path / "nan", commands=bad_commands)
    with pytest.raises(ValueError, match="non-finite"):
        load_manual_trajectory(tmp_path / "nan")

    write_sample(tmp_path / "order", meta_overrides={"actuators": ACTUATORS[::-1]})
    with pytest.raises(ValueError, match="actuator order"):
        load_manual_trajectory(tmp_path / "order")


def test_select_slices_copies_and_preserves_last_requested_endpoint():
    trajectory = JointTrajectory("demo", np.array([2., 3., 5., 8., 9.]),
                                 np.arange(70.).reshape(5, 2, 7))
    selected = trajectory.select(1, 5, 2)

    np.testing.assert_array_equal(selected.times_s, [0., 5., 6.])
    np.testing.assert_array_equal(selected.positions_rad, trajectory.positions_rad[[1, 3, 4]])
    selected.positions_rad[0, 0, 0] = -1
    assert trajectory.positions_rad[1, 0, 0] != -1


@pytest.mark.parametrize("start,end,stride", [(0, 0, 1), (-1, 2, 1), (0, 6, 1), (1, 4, 0)])
def test_select_rejects_invalid_range_or_stride(start, end, stride):
    trajectory = JointTrajectory("demo", np.arange(5.), np.zeros((5, 2, 7)))
    with pytest.raises(ValueError):
        trajectory.select(start, end, stride)


def test_excursion_reports_large_changes_without_a_fixed_cap():
    points = np.zeros((2, 2, 7))
    points[1, 0, 2] = np.deg2rad(10)
    trajectory = JointTrajectory("boundary", np.array([0., 1.]), points)
    points[1, 0, 2] = np.deg2rad(45)
    assert measure_excursion(trajectory, ("left",))["A"][2] == pytest.approx(np.deg2rad(45))


def test_excursion_is_checked_against_live_origins_for_each_selected_side():
    points = np.zeros((2, 2, 7))
    points[:, 1, 4] = [0.2, 0.2 + np.deg2rad(10.2)]
    trajectory = JointTrajectory("right", np.array([0., 1.]), points)
    origin = np.zeros(7)
    origin[4] = 0.2
    origins = {"B": origin}
    assert measure_excursion(trajectory, ("right",), origins)["B"][4] == pytest.approx(np.deg2rad(10.2))


def test_plan_return_to_start_has_smoothstep_endpoints_and_bounded_path():
    points = np.zeros((3, 2, 7))
    points[0, 0] = np.deg2rad(np.arange(7))
    trajectory = JointTrajectory("return", np.array([0., 1., 2.]), points)
    origin = np.deg2rad(np.full(7, 8.0))
    plan = plan_return_to_start(trajectory, ("left",), {"A": origin}, duration_s=2, fps=2)
    path = plan["A"]

    assert path.shape == (5, 7)
    np.testing.assert_allclose(path[0], origin)
    np.testing.assert_allclose(path[-1], points[0, 0])
    np.testing.assert_allclose(path[1], origin + 0.15625 * (points[0, 0] - origin))
    assert np.max(np.abs(path - origin)) <= np.deg2rad(10) + 1e-9


@pytest.mark.parametrize("duration,fps", [(0, 30), (1, 0), (float("inf"), 30), (1, float("nan"))])
def test_plan_return_rejects_invalid_timing(duration, fps):
    trajectory = JointTrajectory("demo", np.array([0., 1.]), np.zeros((2, 2, 7)))
    with pytest.raises(ValueError, match="positive"):
        plan_return_to_start(trajectory, ("left",), {"A": np.zeros(7)}, duration, fps)


def test_plan_return_accepts_trajectory_with_large_later_movement():
    points = np.zeros((2, 2, 7))
    points[1, 0, 0] = np.deg2rad(10.1)
    trajectory = JointTrajectory("unsafe", np.array([0., 1.]), points)
    path = plan_return_to_start(trajectory, ("left",), {"A": np.zeros(7)})["A"]
    np.testing.assert_array_equal(path[-1], points[0, 0])


def test_live_check_uses_all_selected_samples_even_when_preview_is_downsampled(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from robot_integration.body.tianji import trajectory as module

    commands = np.zeros((6, 16))
    commands[1, 0] = 0.3  # Would be skipped by stride 3.
    directory = write_sample(tmp_path / "recording", times=np.arange(7.), commands=commands)
    seen = []
    monkeypatch.setattr(module, "load_tianji_config", lambda _: SimpleNamespace(ip="127.0.0.1", playback_max_speed_deg_s=0.5))
    monkeypatch.setattr(module, "check_current", lambda path, sides, host, speed: seen.append(path.positions_rad.copy()))

    assert module.main([str(directory), "--stride", "3", "--check-current", "--config", "unused"]) == 0
    assert len(seen[0]) == 6
    assert seen[0][1, 0, 0] == 0.3


def test_raw_position_limits_detect_transient_outlier():
    from types import SimpleNamespace
    from robot_integration.body.tianji.trajectory import validate_position_limits

    points = np.zeros((4, 2, 7))
    points[1, 0, 3] = 1.1
    trajectory = JointTrajectory('raw', np.arange(4.), points)
    config = SimpleNamespace(joint_limits_rad={'A': ((-1., 1.),) * 7})
    with pytest.raises(ValueError, match='joint 4 exceeds'):
        validate_position_limits(trajectory, ('left',), config)
    validate_position_limits(trajectory.select(0, None, 2), ('left',), config)


@pytest.mark.parametrize('meta,reason', [([], 'metadata object'),
    ({'schema': 'marvin-manual-v1', 'arms': ['L', 'R'], 'actuators': ACTUATORS,
      'units': 'deg'}, 'radians'),
    ({'schema': 'marvin-manual-v1', 'arms': ['L', 'R'], 'actuators': 123}, 'actuator order')])
def test_offline_load_rejects_invalid_metadata_and_units(tmp_path, meta, reason):
    directory = write_sample(tmp_path / 'bad')
    (directory / 'meta.json').write_text(json.dumps(meta))
    with pytest.raises(ValueError, match=reason):
        load_manual_trajectory(directory)


def test_static_preflight_checks_known_limit_even_when_other_side_missing():
    from robot_integration.body.tianji.trajectory import preflight_trajectory
    points = np.zeros((3, 2, 7))
    points[1, 0, 2] = .5
    trajectory = JointTrajectory('skipped', np.array([0., .1, .2]), points)
    with pytest.raises(ValueError, match=r'left/A joint 3.*point 1'):
        preflight_trajectory(trajectory, ('left', 'right'), {'A': [(-.1, .1)] * 7})
    result = preflight_trajectory(trajectory, ('left', 'right'), {'A': [(-1., 1.)] * 7})
    assert result.unverified_arms == ('B',)


def test_static_preflight_rejects_too_long_and_speed_scaled_paths_before_begin():
    from types import SimpleNamespace
    from robot_integration.body.tianji.controller_playback import play_on_controller
    cfg = SimpleNamespace(read_only=False, arms={'A', 'B'}, joint_limits_rad={a: ((-10., 10.),) * 7 for a in ('A', 'B')})
    points = np.zeros((3, 2, 7))
    points[1:, 0, 0] = 1.
    for times in ([0., .001, 1.], [0., 30_000., 50_000.]):
        trajectory = JointTrajectory('large', np.array(times), points)
        with pytest.raises(ValueError, match='one million'):
            play_on_controller(trajectory, cfg, None, None, max_speed_rad_s=.01)


def test_preflight_cli_uses_raw_points_and_never_opens_hardware(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from robot_integration.body.tianji import trajectory as module
    monkeypatch.setattr(module, 'load_tianji_config', lambda _: SimpleNamespace(
        playback_max_speed_deg_s=1., joint_limits_rad={'A': ((-.25, .25),) * 7}))
    commands = np.zeros((4, 16))
    commands[1, 0] = .5
    path = write_sample(tmp_path / 'preflight', times=np.arange(5.), commands=commands)
    with pytest.raises(SystemExit) as exc:
        module.main([str(path), '--preflight', '--stride', '3'])
    assert exc.value.code == 1


def test_input_header_cannot_request_unbounded_array(tmp_path):
    import io
    from zipfile import ZipFile
    directory = write_sample(tmp_path / 'oversized')
    with ZipFile(directory / 'trajectory.npz', 'r') as archive:
        times = archive.read('time.npy')
    header = io.BytesIO()
    np.lib.format.write_array_header_1_0(header, dict(descr='<f8', fortran_order=False, shape=(2_000_000, 16)))
    with ZipFile(directory / 'trajectory.npz', 'w') as archive:
        archive.writestr('time.npy', times)
        archive.writestr('ctrl.npy', header.getvalue())
    with pytest.raises(ValueError, match='one million'):
        load_manual_trajectory(directory)

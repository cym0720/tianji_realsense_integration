"""Independent-review regressions through the production manager and join."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from test_depth import color, depth
from test_whole_body_sync import snapshot, AffineClockMap, ClockEstimate
from robot_integration.camera.manager import CameraManager, CameraHealth
from robot_integration.camera.rgbd import RGBDCameraAPI
from robot_integration.information.whole_body_sync import WholeBodySynchronizer
from robot_integration.parameters.camera import CameraConfig, DepthConfig, Settings

MS = 1_000_000
T = 2000 * MS
NAMES = ('head', 'left', 'right')


def setup(rgbd=False, limit=None):
    manager = CameraManager(Settings(tuple(CameraConfig(n, n, 2, 1, 30,
        depth=DepthConfig(True, 2, 1, 30)) for n in NAMES), 'head', max_age_ms=300, max_skew_ms=100))
    manager._health = {n: CameraHealth(True, 0, 0, None) for n in NAMES}
    source = RGBDCameraAPI(manager) if rgbd else manager
    rows = [snapshot(10, T-100*MS)]
    status = SimpleNamespace(get_snapshot_history=lambda **kw: tuple(rows))
    clock = SimpleNamespace(ready_estimate=lambda *a, **kw: ClockEstimate(
        AffineClockMap(0, 100*MS, 1., 0, 8), T, T-100*MS, 2000, generation=1))
    return manager, rows, WholeBodySynchronizer(status, source, clock, cameras=NAMES, max_camera_span_ns=limit)


def store(m, n, stream, number, t, hw=None):
    frame = (color if stream == 'color' else depth)(n, t, number)
    frame = replace(frame, device_timestamp_ms=t/MS if hw is None else hw)
    return m._store(n, stream, frame, (m.buffers if stream == 'color' else m.depth_buffers)[n])


@pytest.mark.parametrize('name', ['head', 'right'])
def test_internal_reset_is_new_data_epoch(monkeypatch, name):
    m, rows, s = setup()
    for i, number in enumerate([9000, 0, 1, 2, 3]):
        now = T+i*33*MS
        monkeypatch.setattr('time.monotonic_ns', lambda: now+2*MS)
        for n in NAMES:
            assert store(m, n, 'color', number if n == name else 9000+i, now)
        if i:
            rows.append(snapshot(10+i, now-100*MS))
        obs = s.sample().observation
        assert obs is not None
        assert not obs.timing[f'camera.{name}'].reused
    assert m.latest_frame(name).data_epoch != m.latest_frame(next(n for n in NAMES if n != name)).data_epoch
    assert not store(m, name, 'color', 2, now-MS, 10.)  # late ingress cannot reset the epoch
    epoch = m.latest_frame(name).data_epoch
    assert not store(m, name, 'color', 2, now+MS, (now-33*MS)/MS)
    assert m.latest_frame(name).data_epoch == epoch


@pytest.mark.parametrize('name', ['head', 'right'])
@pytest.mark.parametrize('first', ['color', 'depth'])
def test_rgbd_reset_drops_old_peer_until_new_evidence(monkeypatch, name, first):
    m, rows, s = setup(True)
    other = 'depth' if first == 'color' else 'color'
    now = T
    monkeypatch.setattr('time.monotonic_ns', lambda: now+2*MS)
    for n in NAMES:
        for stream in ('color', 'depth'):
            assert store(m, n, stream, 20, now, 100.)
    assert s.sample().observation is not None
    now += 10*MS
    assert store(m, name, first, 0, now, 0.)
    assert not store(m, name, other, 20, now, 100.)
    assert RGBDCameraAPI(m).latest_frameset() is None
    assert s.sample().observation is None
    now += 10*MS
    assert store(m, name, other, 21, now, 105.)
    if name != 'head':
        assert store(m, 'head', 'color', 21, now)
    obs = s.sample().observation
    assert obs is not None
    pair = obs.cameras.frames[name]
    assert pair.color.data_epoch == pair.depth.data_epoch
    assert {pair.color.number, pair.depth.number} == {0, 21}


@pytest.mark.parametrize('rgbd', [False, True])
@pytest.mark.parametrize('extra', [0, 1])
def test_group_span_boundary(monkeypatch, rgbd, extra):
    m, rows, s = setup(rgbd, 100*MS)
    monkeypatch.setattr('time.monotonic_ns', lambda: T+60*MS)
    for n, dt in zip(NAMES, [0, -50*MS, 50*MS+extra]):
        assert store(m, n, 'color', 1, T+dt)
        if rgbd:
            assert store(m, n, 'depth', 2, T+dt)
    result = s.sample()
    assert (result.observation is None) == bool(extra)
    if extra:
        assert any(r.startswith('camera_group_span:') for r in result.reasons)

@pytest.mark.parametrize('cli,expected', [(None, None), (None, 42_000_000), ('25', 25_000_000)])
def test_diagnostic_wires_group_span(tmp_path, monkeypatch, cli, expected):
    from robot_integration.diagnostics import whole_body_sync as diagnostic
    path = tmp_path / 'camera.yaml'
    path.write_text('devices: [{name: head, serial: test}]\n'
        'default_profile: preview_usb2\nprofiles: {preview_usb2: {defaults: {width: 2, height: 1, fps: 30}}}\n'
        'sync: {reference: head' + (', max_camera_span_ms: 42' if expected else '') + '}\n')
    monkeypatch.setattr(diagnostic, 'ControllerClient', lambda *a: object())
    monkeypatch.setattr(diagnostic, 'ClockMonitor', lambda *a: object())
    class StopBeforeIO(Exception):
        pass
    def check(*a, **kw):
        assert kw.get('max_camera_span_ns') == expected
        raise StopBeforeIO
    monkeypatch.setattr(diagnostic, 'WholeBodySynchronizer', check)
    with pytest.raises(StopBeforeIO):
        diagnostic.main(['--camera-config', str(path)] + (['--max-camera-span-ms', cli] if cli else []))


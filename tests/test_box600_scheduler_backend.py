import io
import time
from types import SimpleNamespace

import numpy as np
import pytest

from adapters.openrail import box600_scheduler_backend as backend
from adapters.openrail.box600_live_diagnostic import TIMING


def fixture():
    cfg = {
        'camera': {'source': 'offline fixture', 'mode': 'native_640x360'},
        'joints': {'source': 'offline fixture', 'source_order': list(range(14)),
                   'signs': [1]*14, 'zeros_rad': [0]*14,
                   'limits_rad': [[-1, 1]]*14, 'jump_rad': [.1]*14},
        'grippers': {side: {'source': 'offline fixture', 'raw': [100, 900], 'meters': [0, .08]}
                     for side in ('left', 'right')},
    }
    img = np.zeros((360, 640, 3), dtype=np.uint8)
    obs = {'obs.state': [0]*14+[.3, .3],
           'readonly_evidence': {'timing': {k: {'reused': False} for k in TIMING}},
           **{'cam.'+k: img for k in ('head', 'hand_left', 'hand_right')}}
    return cfg, obs


def test_reply_uses_scheduler_format_and_scale_and_stop_discards_inflight(monkeypatch):
    cfg, obs = fixture()
    server = SimpleNamespace(stdin=io.BytesIO(), stdout=None)
    model = backend.Box600SchedulerBackend(cfg, server)
    raw = np.tile(np.array([.01]*14+[.02, .02], dtype='<f4'), (50, 1))
    monkeypatch.setattr(backend, 'read_exact', lambda *_: raw.tobytes())
    obs['ref_timestamp'] = time.monotonic_ns()
    pred = model.predict(obs, time.perf_counter(), 1)
    accepted = []
    assert model.publish_if_current(pred, accepted.append)
    np.testing.assert_allclose(accepted[0]['data']['pred_action'][0], [.01]*14+[.3, .3])

    def stop_before_reply(*_):
        model.invalidate()
        return raw.tobytes()

    monkeypatch.setattr(backend, 'read_exact', stop_before_reply)
    obs['ref_timestamp'] = time.monotonic_ns()
    late = model.predict(obs, time.perf_counter(), 2)
    assert not model.publish_if_current(late, accepted.append)
    assert len(accepted) == 1


def test_first_prediction_reports_axis_and_keeps_jump_guard(monkeypatch):
    cfg, obs = fixture()
    cfg['joints']['jump_rad'] = [.05]*14
    model = backend.Box600SchedulerBackend(cfg, SimpleNamespace(stdin=io.BytesIO(), stdout=None))
    raw = np.tile(np.array([0]*14+[.02,.02], dtype='<f4'), (50, 1))
    raw[:,6] = .051823
    monkeypatch.setattr(backend, 'read_exact', lambda *_: raw.tobytes())
    obs['ref_timestamp'] = time.monotonic_ns()
    with pytest.raises(backend.RejectedActionChunk, match=r'first.*left J7.*0.051823.*0.050000'):
        model.predict(obs, time.perf_counter(), 1)
    raw[:,6] = .049
    obs['ref_timestamp'] = time.monotonic_ns()
    assert not model.predict(obs, time.perf_counter(), 1).checks['execution_jump_flags']


def test_backend_eof_latches_and_never_retries(monkeypatch):
    cfg, obs = fixture()
    server = SimpleNamespace(stdin=io.BytesIO(), stdout=None)
    model = backend.Box600SchedulerBackend(cfg, server)

    def fail(*_):
        raise EOFError('fixture disconnect')

    monkeypatch.setattr(backend, 'read_exact', fail)
    obs['ref_timestamp'] = time.monotonic_ns()
    with pytest.raises(EOFError):
        model.predict(obs, time.perf_counter(), 1)
    sent = server.stdin.tell()
    model.invalidate()
    with pytest.raises(RuntimeError, match='failed'):
        model.predict(obs, time.perf_counter(), 1)
    assert server.stdin.tell() == sent


def test_missing_mapping_and_invalid_target_block(monkeypatch):
    cfg, obs = fixture()
    server = SimpleNamespace(stdin=io.BytesIO(), stdout=None)
    with pytest.raises(ValueError, match='joint order'):
        backend.Box600SchedulerBackend({'joints': {}}, server)
    model = backend.Box600SchedulerBackend(cfg, server)
    raw = np.tile(np.array([0]*14+[.095, .02], dtype='<f4'), (50, 1))
    monkeypatch.setattr(backend, 'read_exact', lambda *_: raw.tobytes())
    obs['ref_timestamp'] = time.monotonic_ns()
    with pytest.raises(ValueError, match='entire chunk rejected'):
        model.predict(obs, time.perf_counter(), 1)

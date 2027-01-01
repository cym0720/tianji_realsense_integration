import io
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from adapters.openrail import box600_scheduler_backend as backend
from adapters.openrail.box600_vla import bind
from test_box600_scheduler_backend import fixture


def client_fixture(monkeypatch, *, preview=False):
    cfg, frame = fixture()
    log = []
    client = NS(is_control_thread_running=False, is_inference_thread_running=False,
                is_observe_thread_running=False, config=NS(vision=NS(history_frame=False)),
                _process_data=lambda f: (dict(type='vla_obs', ref_timestamp=f['ref_timestamp'],
                                               loc_timestamp=time.perf_counter()), {}),
                realtime_data_manager=NS(update_action_chunk_fitted=lambda x: log.append('commit')),
                stop_control=lambda: log.append('stop'), start_control=lambda: log.append('start'),
                stop_inference=lambda: setattr(client,'is_inference_thread_running',False),
                start_inference=lambda: setattr(client,'is_inference_thread_running',True))
    server = NS(stdin=io.BytesIO(), stdout=None)
    raw = np.tile(np.array([.01]*14+[.02,.02], dtype='<f4'),(50,1))
    monkeypatch.setattr(backend, 'read_exact', lambda *_: raw.tobytes())
    bind(client, cfg, server, preview=preview)
    client.start_inference()
    frame['ref_timestamp'] = time.monotonic_ns()
    return client, client._process_data(frame)[0], log


def test_preview_never_returns_actions_even_if_valid(monkeypatch):
    v, data, log = client_fixture(monkeypatch, preview=True)
    for i, value in enumerate((1.1, .01), 1):
        raw = np.tile(np.array([.01]*14+[.02,.02],dtype='<f4'), (50,1))
        raw[49,0] = value
        monkeypatch.setattr(backend, 'read_exact', lambda *_: raw.tobytes())
        data['ref_timestamp'] = data['_box600_frame']['ref_timestamp'] = time.monotonic_ns()
        assert v._request_inference(data) is None
        preview = v._box600_binding['preview']
        assert preview['count'] == i and preview['limits'] == int(i == 1)
        assert v._box600_binding['latest'] is None and v.is_inference_thread_running
        with pytest.raises(RuntimeError): v.start_control()
        assert not log


def test_live_noise_seed_tracks_observation_not_validation_sample(monkeypatch):
    v, data, _ = client_fixture(monkeypatch)
    seeds = []
    predict = backend.Box600SchedulerBackend.predict
    def capture(self, obs, when, seed):
        seeds.append(seed)
        return predict(self, obs, when, seed)
    monkeypatch.setattr(backend.Box600SchedulerBackend, 'predict', capture)
    for _ in range(2):
        data['ref_timestamp'] = data['_box600_frame']['ref_timestamp'] = time.monotonic_ns()
        v._request_inference(data)
        assert seeds[-1] == data['ref_timestamp']
    assert seeds[0] != seeds[1]


def test_commit_and_stop_while_fitting(monkeypatch):
    v, data, log = client_fixture(monkeypatch)
    assert v._request_inference(data)['data']['pred_action'].shape==(50,16)
    v.realtime_data_manager.update_action_chunk_fitted(None)
    v.start_control()
    v.stop_control()
    assert log==['commit','start','stop']
    with pytest.raises(RuntimeError): v.start_control()
    data['ref_timestamp']=data['_box600_frame']['ref_timestamp']=time.monotonic_ns()
    v._request_inference(data)
    v.stop_control()
    v.realtime_data_manager.update_action_chunk_fitted(None)
    assert log.count('commit')==1


def test_start_uses_committed_chunk_while_next_request_is_in_flight(monkeypatch):
    v, data, log = client_fixture(monkeypatch)
    v._request_inference(data)
    v.realtime_data_manager.update_action_chunk_fitted(None)
    old_ref = data['ref_timestamp']
    data['ref_timestamp'] = data['_box600_frame']['ref_timestamp'] = time.monotonic_ns()
    def during_next_read(*args):
        v.start_control()
        return np.tile(np.array([.01]*14+[.02,.02],dtype='<f4'),(50,1)).tobytes()
    monkeypatch.setattr(backend, 'read_exact', during_next_read)
    v._request_inference(data)
    assert log == ['commit','start']
    monkeypatch.setattr(time,'monotonic_ns',lambda:old_ref+501_000_000)
    with pytest.raises(RuntimeError,match='fresh'):
        v.start_control()


def test_stale_at_actual_commit_and_latch(monkeypatch):
    v, data, log = client_fixture(monkeypatch)
    v._request_inference(data)
    monkeypatch.setattr(time,'monotonic_ns',lambda:data['ref_timestamp']+501_000_000)
    with pytest.raises(TimeoutError): v.realtime_data_manager.update_action_chunk_fitted(None)
    assert log==['stop'] and 'expired' in v.inference_error
    with pytest.raises(RuntimeError): v.start_inference()
    assert v._request_inference(data) is None


def test_large_valid_prediction_does_not_interrupt_control(monkeypatch):
    v, data, log = client_fixture(monkeypatch)
    v._request_inference(data)
    v.realtime_data_manager.update_action_chunk_fitted(None)
    v.start_control()
    v.is_control_thread_running = True
    raw = np.tile(np.array([.01]*14+[.02,.02], dtype='<f4'), (50,1))
    raw[1:,7] = .31
    monkeypatch.setattr(backend, 'read_exact', lambda *_: raw.tobytes())
    data['ref_timestamp'] = data['_box600_frame']['ref_timestamp'] = time.monotonic_ns()
    assert v._request_inference(data)['data']['pred_action'][1,7] == raw[1,7]
    v.realtime_data_manager.update_action_chunk_fitted(None)
    assert log == ['commit','start','commit'] and v.is_inference_thread_running


def test_rejected_model_block_invalidates_start_without_killing_infer(monkeypatch):
    v, data, log = client_fixture(monkeypatch)
    v._request_inference(data)
    v.realtime_data_manager.update_action_chunk_fitted(None)
    def next_frame():
        data['ref_timestamp'] = data['_box600_frame']['ref_timestamp'] = time.monotonic_ns()
        return v._request_inference(data)
    raw = np.tile(np.array([.01]*14+[.02,.02],dtype='<f4'), (50,1))
    monkeypatch.setattr(backend,'read_exact',lambda *_:raw.tobytes())
    raw[0,0] = 1.1  # Physical limit is 1 rad; a large in-range delta is valid.
    with pytest.raises(backend.RejectedActionChunk): next_frame()
    with pytest.raises(RuntimeError): v.start_control()
    assert v.is_inference_thread_running and not v._box600_binding['fault']
    raw[0,0] = .01
    assert next_frame()['data']['type']=='vla_action'
    assert 'start' not in log


def test_disconnect_never_restarts(monkeypatch):
    v, data, log = client_fixture(monkeypatch)
    def disconnect(*_): raise EOFError('wire closed')
    monkeypatch.setattr(backend,'read_exact',disconnect)
    with pytest.raises(EOFError): v._request_inference(data)
    with pytest.raises(RuntimeError): v.start_control()
    assert not v.is_inference_thread_running and log==['stop']

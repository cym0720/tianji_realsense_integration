"""Bind the packaged model to one idle VLAClient, without owning any motion API."""
from copy import deepcopy
import threading
from .box600_openrail_request import Box600OpenRAILRequest
from .box600_scheduler_backend import Box600SchedulerBackend


def bind(client, contract, predictor, *, seed):
    if (client.is_inference_thread_running or client.is_control_thread_running or
            client.is_observe_thread_running or hasattr(client, '_box600_binding')):
        raise RuntimeError('bind once, before starting Observe')
    if client.config.vision.history_frame:
        raise ValueError('Box600 requires single-frame input')
    bridge = Box600OpenRAILRequest(Box600SchedulerBackend(contract, predictor))
    manager = client.realtime_data_manager
    process, commit = client._process_data, manager.update_action_chunk_fitted
    stop, start = client.stop_control, client.start_control
    stop_inference, start_inference = client.stop_inference, client.start_inference
    pending = threading.local()
    lock = threading.RLock()
    state = {'generation': 0, 'fault': None, 'latest': None}

    def process_raw(frame):
        # Copy before JPEG processing or shared-memory slot reuse. No second reader.
        raw = deepcopy(frame)
        data, encoded = process(frame)
        data['_box600_frame'] = raw
        return data, encoded

    def fail(exc):
        with lock:
            state['fault'] = client.inference_error = f'{type(exc).__name__}: {exc}'
            state['latest'] = None
            state['generation'] += 1
            bridge.invalidate()
            stop_inference()
            stop()

    def request(data, timeout_ms=500):
        with lock:
            if state['fault'] or not client.is_inference_thread_running:
                return None
            gen = state['generation']
        try:
            reply = bridge.request(data['_box600_frame'], data, seed=seed, timeout_ms=timeout_ms)
            with lock:
                if gen != state['generation']:
                    return None
                checked = []
                if not bridge.publish(reply, checked.append):
                    raise TimeoutError('Box600 result expired before fitting')
                pending.value = (gen, reply)
                return checked[0]
        except Exception as exc:
            fail(exc)
            raise

    def publish(*args, **kwargs):
        gen, reply = pending.value
        del pending.value
        with lock:
            if gen != state['generation'] or state['fault']:
                return
            if not bridge.publish(reply, lambda _: commit(*args, **kwargs)):
                fail(TimeoutError('Box600 result expired during fitting'))
                raise TimeoutError('Box600 result expired during fitting')
            state['latest'] = reply

    def invalidate():
        state['generation'] += 1
        state['latest'] = None
        bridge.invalidate()

    def halt():
        with lock:
            invalidate()
            try:
                stop()
            except Exception as exc:
                state['fault'] = client.inference_error = str(exc)
                stop_inference()
                raise

    def park():
        with lock:
            invalidate()
            stop_inference()

    def infer():
        with lock:
            if state['fault']:
                raise RuntimeError(state['fault'])
            start_inference()

    def run():
        with lock:
            if state['fault']:
                raise RuntimeError(state['fault'])
            if not client.is_inference_thread_running or state['latest'] is None or not bridge.publish(state['latest'], lambda _: None):
                raise RuntimeError('Start requires a fresh fitted prediction')
            start()

    client._process_data, client._request_inference = process_raw, request
    manager.update_action_chunk_fitted = publish
    client.stop_control, client.start_control = halt, run
    client.stop_inference, client.start_inference = park, infer
    client._box600_binding = state

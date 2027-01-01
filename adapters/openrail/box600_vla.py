"""Bind the packaged model to one idle VLAClient, without owning any motion API."""
from copy import deepcopy
import threading
import time
from .box600_openrail_request import Box600OpenRAILRequest
from .box600_scheduler_backend import Box600SchedulerBackend, RejectedActionChunk


def bind(client, contract, predictor, *, preview=False):
    if (client.is_inference_thread_running or client.is_control_thread_running or
            client.is_observe_thread_running or hasattr(client, '_box600_binding')):
        raise RuntimeError('bind once, before starting Observe')
    if client.config.vision.history_frame:
        raise ValueError('Box600 requires single-frame input')
    bridge = Box600OpenRAILRequest(Box600SchedulerBackend(contract, predictor, preview=preview))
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
        state['reset_sample'] = (raw['ref_timestamp'], raw['obs.state'][:14].copy())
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
            # The predictor needs an integer noise seed, not a fixed validation seed.
            reply = bridge.request(data['_box600_frame'], data,
                                   seed=int(data['ref_timestamp']), timeout_ms=timeout_ms)
            with lock:
                if gen != state['generation']:
                    return None
                if preview:
                    if not isinstance(reply.prediction, dict):
                        raise TypeError('Expected diagnostic summary, not actions')
                    now = time.monotonic_ns()
                    if now > reply.deadline_ns or now - reply.prediction['ref'] > 500_000_000:
                        raise TimeoutError('Box600 preview expired')
                    count = state.get('preview', {}).get('count', 0) + 1
                    state['preview'] = dict(reply.prediction, count=count)
                    return None  # No raw or fitted scheduler entry, even for a valid block.
                checked = []
                if not bridge.publish(reply, checked.append):
                    raise TimeoutError('Box600 result expired before fitting')
                pending.value = (gen, reply)
                return checked[0]
        except RejectedActionChunk:
            # Let OpenRAIL stop Control, invalidate and clear its RDM, and
            # continue Infer. A later good reply cannot restart Control.
            with lock:
                if gen != state['generation']:
                    return None
                invalidate()
            raise
        except Exception as exc:
            fail(exc)
            raise

    cursor = threading.Lock()
    exhausted = True
    deadline = 0

    def publish(*args, **kwargs):
        nonlocal exhausted, deadline
        gen, reply = pending.value
        del pending.value
        with lock:
            if gen != state['generation'] or state['fault']:
                return
            def store(_):
                nonlocal exhausted, deadline
                with cursor:
                    commit(*args, **kwargs)
                    exhausted = False
                    deadline = reply.prediction.response['data']['ref_timestamp'] + 500_000_000
            if not bridge.publish(reply, store):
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
                # END has completed. A failed RobotProxy worker cannot be resumed.
                error = getattr(getattr(client, 'robot', None), 'control_worker_error', None)
                if error and not state.get('worker_error'):
                    state['worker_error'] = error()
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
            if state.get('worker_error'):
                raise RuntimeError(state['worker_error'])
            # A newer *request* does not supersede the RDM's committed
            # trajectory. Stop/invalidation clears latest under this same lock.
            latest = state['latest']
            if (not client.is_inference_thread_running or latest is None or
                    time.monotonic_ns() > min(deadline, latest.deadline_ns)):
                raise RuntimeError('Start requires a fresh fitted prediction')
            start()

    # RDM deliberately clamps its index at the final column. On Tianji this
    # would keep submitting that column forever if the next RPC hung.
    # Never acquire the lifecycle lock from inside VLA's control lock.
    if hasattr(manager, 'get_action_fitted'):
        take = manager.get_action_fitted
        def take_once(mode='control'):
            nonlocal exhausted
            with cursor:
                if mode != 'control':
                    return take(mode=mode)
                if exhausted or time.monotonic_ns() > deadline:
                    exhausted = True
                    raise TimeoutError('Tianji policy chunk exhausted or expired; no fresh replacement')
                values = take(mode=mode)
                if values[0] is not None:
                    exhausted = manager.action_chunk_index >= manager.action_chunk_fitted.shape[1]-1
                return values

        # OpenRAIL stops Control and drains the worker on an execution error.
        # Only a failed release (halt above) or model failure must park Infer.
        manager.get_action_fitted = take_once

    client._process_data, client._request_inference = process_raw, request
    manager.update_action_chunk_fitted = publish
    client.stop_control, client.start_control = halt, run
    client.stop_inference, client.start_inference = park, infer
    client._box600_binding = state

"""Box600 backend for OpenRAIL's existing VLA action-chunk scheduler.

This module has no device or motion authority. The caller owns the predictor,
operator session and scheduler publication lock. Do not install on an Observe
client or publish a response outside the epoch that requested it.
"""
from dataclasses import dataclass
import threading
import time

import numpy as np

from .box600_live_diagnostic import TIMING
from .pi05_box600 import decode, load_contract, make_input, read_exact


@dataclass(frozen=True)
class Prediction:
    epoch: int
    response: dict
    checks: dict
    raw_actions: np.ndarray


class RejectedActionChunk(ValueError):
    """Invalid model output, not a broken predictor transport."""


class Box600SchedulerBackend:
    def __init__(self, contract_document, server, timeout=20, *, preview=False):
        self.preview = preview
        # Execution must explicitly declare the entire permutation, unlike
        # historical offline readers. A diagnostic document is not a contract.
        if 'source_order' not in contract_document.get('joints', {}):
            raise ValueError('verified explicit joint order required')
        self.contract = load_contract(contract_document)
        self.steps = contract_document.get('execution_steps', 50)
        if type(self.steps) is not int or self.steps not in (10, 50):
            raise ValueError('unsupported Box600 execution window')
        self.rolling = 'rolling_limits_rad' in contract_document.get('motion_profiles', {}).get('policy', {})
        self.language=contract_document.get('language')
        self.face=self.language['face'] if self.language else 'F5'
        if self.face not in ('F5','F6'): raise ValueError('unsupported task')
        self.server, self.timeout = server, timeout
        self._lock = threading.Lock()
        self._epoch = 0
        self._busy = self._failed = False
        self._last_timestamp = 0

    def invalidate(self):
        """Invalidate in-flight replies; does not clear the existing RobotProxy queue."""
        with self._lock:
            self._epoch += 1

    def predict(self, obs, loc_timestamp, seed):
        timestamp = int(obs['ref_timestamp'])
        timing = obs['readonly_evidence']['timing']
        if set(timing) != TIMING or any(t['reused'] for t in timing.values()):
            raise ValueError('fresh synchronized input required')
        if type(seed) is not int or seed < 0 or not np.isfinite(loc_timestamp):
            raise ValueError('invalid request metadata')
        with self._lock:
            if self._failed or self._busy:
                raise RuntimeError('predictor failed or request already in flight')
            if timestamp <= self._last_timestamp or not 0 <= time.monotonic_ns()-timestamp <= 500_000_000:
                raise ValueError('stale or repeated input')
            self._busy = True
            self._last_timestamp = timestamp
            epoch = self._epoch
        try:
            state, rgb = make_input(obs, self.contract)
            started = time.monotonic_ns()
            self.server.stdin.write(f'{self.face} {seed}\n'.encode('ascii') + state.tobytes() + rgb.tobytes())
            self.server.stdin.flush()
            raw = np.frombuffer(read_exact(self.server.stdout, 3200, self.timeout), dtype='<f4').reshape(50, 16)
            request_ms = (time.monotonic_ns()-started)/1e6
            targets, checks = decode(raw, state, self.contract)
            checks['execution_steps'] = self.steps
            # Row zero is relative to the observation, not a jump between actions.
            # Keep it for diagnostics; native OpenRAIL owns rolling transitions.
            start = 1 if self.rolling else 0
            checks['execution_jump_flags'] = [flag for flag in checks['joint_jump_flags']
                                              if start <= flag[0] < self.steps]
            if self.preview:
                from robot_integration.information.openrail_workspace import preview_stats
                return preview_stats(checks, request_ms, timestamp)
            if 'grippers' in obs['readonly_evidence']:
                import json
                print(json.dumps(dict(event=self.face+'_RESPONSE', ref=timestamp,
                      state=state.tolist(), raw_grip=[obs['readonly_evidence']['grippers'][s]['position_raw'] for s in ('left','right')],
                      request_ms=request_ms, raw_actions=raw.tolist(), checks=checks)),flush=True)
            if any(checks[k] for k in ('joint_limit_violations', 'execution_jump_flags', 'gripper_uncalibrated_targets')):
                message = 'Box600 target failed configured checks; entire chunk rejected'
                first = [j for t, j in checks['execution_jump_flags'] if t == 0]
                if first:
                    axis = max(first, key=lambda j: abs(checks['first_delta_rad'][j]))
                    side = 'left' if axis < 7 else 'right'
                    gap = checks['first_delta_rad'][axis]
                    message += (f'; first prediction vs observation: {side} J{axis % 7 + 1} '
                                f'delta={gap:.6f} rad, limit={self.contract[5][axis]:.6f} rad')
                raise RejectedActionChunk(message)
            # OpenRAIL's Tianji action ABI expects joint radians and raw/1000;
            # this scaling is after inverse physical calibration, not meters.
            targets[:, 14:] /= 1000
            return Prediction(epoch, {'data': {'type': 'vla_action', 'pred_action': targets[:self.steps].copy(),
                              'ref_timestamp': timestamp, 'loc_timestamp': loc_timestamp}}, checks, raw)
        except RejectedActionChunk:
            raise
        except Exception:
            with self._lock:
                self._failed = True
            raise
        finally:
            with self._lock:
                self._busy = False

    def publish_if_current(self, prediction, publish):
        """Publish only to the scheduler buffer, never to a RobotProxy here."""
        if self.preview:
            return False
        with self._lock:
            timestamp = prediction.response['data']['ref_timestamp']
            if (self._failed or prediction.epoch != self._epoch
                    or timestamp != self._last_timestamp
                    or not 0 <= time.monotonic_ns() - timestamp <= 500_000_000):
                return False
            publish(prediction.response)
            return True

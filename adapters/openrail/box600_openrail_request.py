"""In-process bridge for OpenRAIL's VLA request/response boundary.

Use the original RGB observation before JPEG encoding. The session owner must
invalidate on Stop/Reset and commit under its own scheduler lifecycle guard;
this bridge has no robot, control authority, or independent observation reader.
"""
from dataclasses import dataclass
import time

from .box600_scheduler_backend import Box600SchedulerBackend, Prediction


@dataclass(frozen=True)
class PendingResponse:
    prediction: Prediction | dict
    deadline_ns: int


class Box600OpenRAILRequest:
    def __init__(self, backend: Box600SchedulerBackend):
        self._backend = backend

    def request(self, raw_frame, vla_obs, *, seed: int, timeout_ms: int):
        """Run Box600 against the raw frame corresponding to an OpenRAIL request."""
        if vla_obs.get('type') != 'vla_obs' or vla_obs['ref_timestamp'] != raw_frame['ref_timestamp']:
            raise ValueError('OpenRAIL request and raw frame must refer to the same observation')
        language=self._backend.language
        if language and vla_obs.get('obs',{}).get('language') != [language['prompt']]:
            raise ValueError('OpenRAIL and predictor language mismatch')
        if type(timeout_ms) is not int or timeout_ms <= 0:
            raise ValueError('positive request timeout required')
        deadline_ns = time.monotonic_ns() + timeout_ms * 1_000_000
        prediction = self._backend.predict(raw_frame, vla_obs['loc_timestamp'], seed)
        return PendingResponse(prediction, deadline_ns)

    def publish(self, pending: PendingResponse, publish):
        """Call from the scheduler commit point, not from the predictor thread."""
        delivered = False

        def publish_before_deadline(reply):
            nonlocal delivered
            if time.monotonic_ns() <= pending.deadline_ns:
                publish(reply)
                delivered = True

        self._backend.publish_if_current(pending.prediction, publish_before_deadline)
        return delivered

    def invalidate(self):
        """Invalidate predictor replies; scheduler/RobotProxy queue cleanup is separate."""
        self._backend.invalidate()

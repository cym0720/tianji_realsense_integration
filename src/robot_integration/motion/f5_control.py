"""One F5 policy window on the worker's existing feedback and motion session."""
import threading
import time
import numpy as np

from .dynamic_reset import check_anchor, check_stationary, position_anchor, scene, verify
from .policy_replay import plan_joint_replay
from .recorded_policy_replay import positions, wait_fresh_feedback
from .reset_feedback import advanced, serials, verify_open

PERIOD = .04
MAX_AGE = 500_000_000


def start_error(sample, target):
    if not sample or not 0 <= time.monotonic_ns()-sample[0] <= MAX_AGE:
        return 'Control 等待新观测'
    delta = float(np.max(np.abs(np.asarray(sample[1])-target)))
    if not np.isfinite(delta) or delta > .002:
        return f'Control 未在 F5 起点，最大关节差 {delta:.5f} rad'
    return ''


def plan_window(route, start, observed, chunk, geometry, cancelled):
    verify(route)
    q = np.asarray(chunk, dtype=float)
    obs = np.asarray(observed, dtype=float)
    if q.shape != (10, 16) or obs.shape != (14,) or not np.isfinite(q).all() or not np.isfinite(obs).all():
        raise ValueError('F5 requires ten finite absolute arm/gripper targets and one arm observation')
    if not np.all(q[:, 14:] == 1.):
        raise ValueError('F5 arm-only stage requires both grippers fully open')
    if np.max(abs(start - obs)) > .002:
        raise ValueError('pose changed since inference')
    plan = plan_joint_replay(start, q[:, :14], raw_fps=25, speed=.125, period_s=PERIOD,
                             velocity_limit=.8, acceleration_limit=1.6,
                             lower=route['lower_rad'], upper=route['upper_rad'], max_duration_s=12.)
    if not geometry.validate([(None, plan.collision_samples_rad)], cancelled, endpoint_floor=False):
        if cancelled():
            raise InterruptedError('cancelled in geometry check')
        raise ValueError('F5 geometry: ' + geometry.reason)
    return plan


def settled(snapshot, target, generation, seq):
    stable = 0
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        time.sleep(.02)
        snap = snapshot()
        if snap.connection_generation != generation:
            raise RuntimeError('feedback generation changed')
        verify_open(snap)
        if not advanced(serials(snap), seq):
            continue
        seq = serials(snap)
        error = float(np.max(abs(positions(snap)-target)))
        ok = error <= .002 and np.max(abs(positions(snap, 'velocities_rad_s'))) <= .005
        stable = stable + 1 if ok else 0
        if stable == 3:
            return error
    raise TimeoutError('dual-arm arrival not confirmed')


class Window:
    def __init__(self, motion, snapshot, route, ref, observed, chunk):
        self.motion, self.snapshot, self.route = motion, snapshot, route
        self.ref, self.observed, self.chunk = ref, observed, chunk
        self.result: dict = dict(ref=ref, sent=0, arrived=False, released=False)
        self.cancel = threading.Event()
        self.heartbeat = time.monotonic()
        self.thread = threading.Thread(target=self._run, name='f5-policy')

    def cancelled(self):
        return self.cancel.is_set() or time.monotonic()-self.heartbeat > .65

    def status(self):
        self.heartbeat = time.monotonic()
        return dict(self.result, running=self.thread.is_alive())

    def stop(self):
        self.cancel.set()
        self.thread.join(10)
        if self.thread.is_alive() or not self.result['released']:
            raise RuntimeError('F5 release not confirmed')

    def _run(self):
        try:
            try:
                self._execute()
            finally:
                self.motion.finish()
                self.result['released'] = True
        except InterruptedError as exc:
            self.result['cancelled'] = str(exc)
        except Exception as exc:
            self.result['error'] = str(exc) or type(exc).__name__

    def _execute(self):
        first = check_stationary(self.snapshot, positions, self.cancelled, time)
        start = positions(first)
        plan = plan_window(self.route, start, self.observed, self.chunk,
                           scene(self.route['model_xml']), self.cancelled)
        fresh = check_stationary(self.snapshot, positions, self.cancelled, time)
        check_anchor(first, fresh, positions, self.cancelled)
        self.result.update(duration_s=plan.duration_s, points=len(plan.positions_rad)-1)
        if not 0 <= time.monotonic_ns()-self.ref <= MAX_AGE:
            raise TimeoutError('F5 prediction expired before BEGIN')
        def guard(read):
            return position_anchor(fresh, read, positions, self.cancelled)
        self.motion.send(start, planned=True, start_guard=guard)
        generation = fresh.connection_generation
        previous = start
        for i, q in enumerate(plan.positions_rad[1:], 1):
            anchor = self.snapshot()
            if anchor.connection_generation != generation:
                raise RuntimeError('feedback generation changed')
            if self.cancel.wait(PERIOD) or self.cancelled():
                raise InterruptedError('Stop or heartbeat lost')
            wait_fresh_feedback(self.snapshot, previous, serials(anchor), generation, .05)
            if self.cancelled():
                raise InterruptedError('Stop or heartbeat lost')
            self.motion.send(q, planned=True)
            previous = q
            self.result['sent'] = i
        last = serials(self.snapshot())
        self.motion.finish()
        error = settled(self.snapshot, previous, generation, last)
        self.result.update(arrived=True, max_final_error_rad=error)

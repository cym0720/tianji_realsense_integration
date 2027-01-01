"""Bounded controller sessions for OpenRAIL's continuous action stream."""
import math
import logging
import threading
import time

from robot_integration.controller_client.control import ControllerControlClient
from robot_integration.motion.reset_feedback import StartMismatch


class PreTargetReleased(StartMismatch):
    """The controller confirmed stopped and released; no trajectory ran."""

logger = logging.getLogger(__name__)


class MotionSession:
    """One command owner; end an idle session instead of keeping the SDK busy."""

    _MIN_SEND_INTERVAL_S = 0.04


    def __init__(self, snapshot, *, port=5762, enabled=False, idle_s=1.0,
                 max_delta_rad=0.05, client_factory=ControllerControlClient, profiles=None):
        from .motion_limits import bounds,settings
        if profiles is None:
            legacy=settings()['legacy']
            profiles=dict(reset=legacy,policy=legacy)
        self.bounds={k:bounds(profiles[k]) for k in ('policy','reset')}
        self._rolling_limits = profiles['policy'].get('rolling_limits_rad')
        if self._rolling_limits is not None and (len(self._rolling_limits) != 14 or any(
                not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi
                for lo,hi in self._rolling_limits)):
            raise ValueError('invalid fitted joint limits')
        self._velocity=(0.,)*14
        if type(enabled) is not bool or not 0 < idle_s < 4 or not 0 < max_delta_rad <= 0.1:
            raise ValueError('invalid motion session settings')
        self._snapshot = snapshot
        self._port, self._enabled, self._idle_s = port, enabled, idle_s
        self._max_delta_rad, self._factory = max_delta_rad, client_factory
        self._lock = threading.RLock()
        self._client = None
        self._last_sent = None
        self._last_target = None
        self._reference = None
        self._gripper_targets = {}
        self._gripper_sent = {}
        self._clamp_warned = False
        self._failure = None
        self._stop = threading.Event()
        self._watcher = threading.Thread(target=self._watch, name='openrail-motion-idle', daemon=True)
        self._watcher.start()

    def send(self, values, grippers=None, *, profile='policy', planned_dt=None, start_guard=None, planned=False, rolling=False):
        values = tuple(values)
        if any(isinstance(x, bool) for x in values):
            raise ValueError('arm action cannot contain booleans')
        values = tuple(float(x) for x in values)
        if len(values) != 14 or not all(math.isfinite(x) for x in values):
            raise ValueError('arm action must contain 14 finite joint positions in radians')
        if grippers is not None:
            grippers = tuple(grippers)
            if len(grippers) != 2 or any(isinstance(x, bool) or not math.isfinite(float(x)) or not 0 <= float(x) <= 1 for x in grippers):
                raise ValueError('gripper action must contain two normalized raw positions in 0..1')
            grippers = tuple(round(float(x) * 1000) for x in grippers)
        with self._lock:
            rejected = []
            if not self._enabled:
                raise PermissionError('OpenRAIL motion is disabled in robot configuration')
            if self._failure is not None:
                raise RuntimeError('motion session failed; inspect controller before restarting') from self._failure
            if planned and profile != 'policy':
                raise ValueError('planned policy targets require the policy profile')
            if rolling and (planned or profile != 'policy'):
                raise ValueError('rolling requires the live policy stream')
            # Only the verified rolling profile accepts distant fitted references.
            # Check the fitted output too: splines can overshoot legal waypoints.
            native_rolling = rolling and self._rolling_limits is not None
            tracking = rolling and self._client is not None and self._reference is not None
            if native_rolling:
                self._check_limits(values)
                if self._last_target is not None:
                    self._check_distance(self._last_target)
            elif tracking:
                self._check_distance(self._last_target)
                if any(abs(a-b) > self._max_delta_rad for a,b in zip(values,self._reference)):
                    raise ValueError('rolling joint reference discontinuity')
            elif not planned:
                self._check_distance(values)
            try:
                if self._client is None:
                    self._client = self._factory(port=self._port, timeout_s=8)
                    self._client.connect()
                    self._client.begin_motion()
                    # Position-mode preparation can take hundreds of ms. Anchor
                    # the first controller setpoint to fresh physical feedback;
                    # never burst queued OpenRAIL points to catch up afterwards.
                    if start_guard is None:
                        snap = self._snapshot()
                    else:
                        try:
                            snap = start_guard(self._snapshot)
                        except Exception as cause:
                            # Only a session-bound completion confirms both arms stopped.
                            try:
                                self._client.cancel_before_target()
                            except Exception as cancel_error:
                                raise RuntimeError(f'首点前复核失败：{cause}；未发目标，释放未确认：{cancel_error}') from cancel_error
                            self._client = None
                            raise PreTargetReleased(f'首点前已停稳并释放，未发目标：{cause}') from cause
                    initial = tuple(snap.arms['left'].positions_rad + snap.arms['right'].positions_rad)
                    if native_rolling:
                        self._check_limits(initial)
                    self._client.send_joint_target({'A': initial[:7], 'B': initial[7:]})
                    self._velocity = (0.,)*14
                    self._last_target = initial
                    self._last_sent = time.monotonic()
                remaining = self._last_sent + self._MIN_SEND_INTERVAL_S - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                if not planned and not tracking and not native_rolling:
                    self._check_distance(values)
                # The previous command was acknowledged before _last_sent, so
                # the controller's receive interval is at least this long.
                dt = min(time.monotonic() - self._last_sent, 0.1)
                if planned_dt is not None:
                    if profile!='reset' or not self._MIN_SEND_INTERVAL_S<=planned_dt<=dt+1e-6:
                        raise ValueError('invalid reset pacing')
                    dt=planned_dt  # never catch up after an ACK delay
                speed, accel = self.bounds[profile]
                velocity=[]
                for prev,target,old in zip(self._last_target,values,self._velocity):
                    delta=target-prev
                    if planned:
                        v=delta/dt
                        if abs(v)>speed+1e-9 or abs(v-old)>accel*dt+1e-9:
                            raise ValueError('planned target exceeds velocity or acceleration profile')
                    else:
                        desired=max(-speed,min(speed,delta/dt))
                        if profile=='policy':
                            brake=math.sqrt(2*accel*abs(delta)+(accel*dt)**2)-accel*dt
                            desired=math.copysign(min(abs(desired),brake),delta)
                        v=max(old-accel*dt,min(old+accel*dt,desired))
                        if abs(v*dt)>abs(delta)+1e-9 or v*delta<0:
                            raise RuntimeError('target change exceeds safe deceleration envelope')
                    velocity.append(v)
                limited=values if planned else tuple(target if abs(prev+v*dt-target)<1e-12 else prev+v*dt
                              for prev,v,target in zip(self._last_target,velocity,values))
                if native_rolling:
                    self._check_limits(limited)
                if planned or rolling:
                    # Compare the point actually being sent with live feedback,
                    # not a distant waypoint that has yet to be interpolated.
                    self._check_distance(limited)
                self._velocity=tuple(velocity)
                if not self._clamp_warned and any(abs(a - b) > 1e-9 for a, b in zip(limited, values)):
                    logger.warning('OpenRAIL arm target is rate-limited; output may lag the requested action')
                    self._clamp_warned = True
                self._client.send_joint_target({'A': limited[:7], 'B': limited[7:]})
                self._last_sent = time.monotonic()
                self._last_target = limited
                self._reference = values if rolling else None
                if grippers is not None:
                    for arm, raw in zip(('A', 'B'), grippers):
                        now = time.monotonic()
                        if self._gripper_targets.get(arm) == raw or now - self._gripper_sent.get(arm, 0) < .25:
                            continue
                        try:
                            self._client.send_gripper_target(arm, raw)
                        except PermissionError as exc:
                            if 'gripper_not_ready' not in str(exc):
                                raise
                            logger.warning('Gripper %s is not ready; target was rejected', arm)
                            self._gripper_sent[arm] = now
                            rejected.append(arm)
                            continue
                        self._gripper_targets[arm] = raw
                        self._gripper_sent[arm] = now
                return tuple(rejected)
            except PreTargetReleased:
                raise
            except Exception as exc:
                self._failure = exc
                if self._client is not None:
                    self._client.close()
                    self._client = None
                raise

    def _check_limits(self, values):
        if len(values) != 14 or any(not lo <= x <= hi for x,(lo,hi) in zip(values,self._rolling_limits)):
            raise ValueError('rolling joint position outside installed limits')

    def _check_distance(self, values):
        snap = self._snapshot()
        positions = tuple(snap.arms[s].positions_rad for s in ('left', 'right'))
        if any(not abs(values[i*7+j] - positions[i][j]) <= self._max_delta_rad
               for i in range(2) for j in range(7)):
            raise ValueError('arm target exceeds allowed distance from fresh feedback')

    def move_to(self, values, grippers=None):
        """Drive one manual target with bounded points and confirm completion."""
        target = tuple(float(x) for x in values)
        deadline = time.monotonic() + 30
        while True:
            rejected = self.send(target, grippers)
            if rejected:
                self.finish()
                raise RuntimeError('gripper not ready: ' + ', '.join(rejected))
            with self._lock:
                reached = self._last_target is not None and all(
                    abs(a - b) <= 1e-9 for a, b in zip(self._last_target, target))
            if reached:
                self.finish()
                return
            if time.monotonic() >= deadline:
                raise TimeoutError('manual target did not converge within 30 seconds')

    def finish(self):
        with self._lock:
            if self._client is None:
                if self._failure is not None:
                    raise RuntimeError('motion session failed; inspect controller') from self._failure
                return
            client, self._client = self._client, None
            try:
                client.finish_motion()
            except Exception as exc:
                self._failure = exc
                client.close()
                raise
            finally:
                self._last_sent = None
                self._last_target = None
                self._reference = None
                self._clamp_warned = False
                self._gripper_targets.clear()
                self._gripper_sent.clear()

    def _watch(self):
        while not self._stop.wait(.05):
            with self._lock:
                if self._client is None or self._last_sent is None or time.monotonic() - self._last_sent < self._idle_s:
                    continue
                try:
                    self.finish()
                except Exception:
                    # The next control call surfaces the latched error.
                    logger.exception('OpenRAIL idle motion session could not finish')

    def close(self):
        self._stop.set()
        # finish_motion can wait for physical feedback up to the client timeout.
        self._watcher.join(timeout=10)
        if self._watcher.is_alive():
            raise RuntimeError('motion watcher did not stop')
        self.finish()

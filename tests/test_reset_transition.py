"""Use the real protocol precondition: END cannot precede the first TARGET."""
from types import SimpleNamespace as NS
import pytest
from adapters.openrail.motion import MotionSession
from test_openrail_motion import FakeClient
from adapters.openrail.tianji_reset import positions
from robot_integration.motion.dynamic_reset import position_anchor


def sample(seq, mode=1, speed=0., offset=0.):
    return NS(connection_generation=1, gripper_is_usable=lambda *_: True,
              grippers={s:NS(position_raw=1000) for s in ('left','right')},
              arms={s:NS(mode=mode, frame_serial=seq, positions_rad=(offset,)*7,
                         velocities_rad_s=(speed,)*7) for s in ('left','right')})


def test_position_transition_requires_three_new_settled_pairs():
    stream = iter([sample(2,101), sample(3,speed=.008), sample(4), sample(4), sample(5), sample(6)])
    snap = position_anchor(sample(1,0), lambda:next(stream), positions, lambda:False)
    assert snap.arms['right'].frame_serial == 6


def test_never_end_empty_session_or_mask_first_error():
    class Strict(FakeClient):
        def finish_motion(self):
            self.commands.append('END')
            raise RuntimeError('no target has been accepted')
    m = MotionSession(lambda:sample(1), enabled=True, client_factory=Strict)
    def guard(_): raise ValueError('arm moved')
    try:
        with pytest.raises(RuntimeError,match='arm moved'):
            m.send([0.]*14, profile='reset', start_guard=guard)
        assert Strict.instances[-1].commands == ['connect','begin','close']
        assert m._failure and m._client is None
    finally:
        with pytest.raises(RuntimeError,match="inspect controller"):
            m.close()


@pytest.mark.parametrize('lost', [False, True])
def test_pre_target_cancel_requires_controller_confirmation(lost):
    class Cancellable(FakeClient):
        def cancel_before_target(self):
            self.commands.append('cancel')
            if lost:
                raise ConnectionError('lost ack')
            self.close()
    from robot_integration.motion.reset_feedback import StartMismatch, fault_result
    m = MotionSession(lambda:sample(1), enabled=True, client_factory=Cancellable)
    def guard(_): raise ValueError('arm moved')
    try:
        with pytest.raises(RuntimeError if lost else StartMismatch,match='arm moved') as err:
            m.send([0.]*14, profile='reset', start_guard=guard)
        assert Cancellable.instances[-1].commands == ['connect','begin','cancel','close']
        assert (m._failure is not None) == lost and m._client is None
        assert ('clear_id' in fault_result(err.value,not lost)) == (not lost)
    finally:
        if lost:
            with pytest.raises(RuntimeError): m.close()
        else: m.close()


def test_position_abort_and_drift():
    with pytest.raises(InterruptedError):
        position_anchor(sample(1),lambda:sample(2),positions,lambda:True)
    with pytest.raises(ValueError,match='变化'):
        position_anchor(sample(1),lambda:sample(2,offset=.002),positions,lambda:False)

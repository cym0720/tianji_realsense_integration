"""Borrow the whole-body worker's existing telemetry connection."""
from robot_integration.information.robot import ArmState

SIDES = {'left': 'A', 'right': 'B'}


class BorrowedFeedback:
    def __init__(self, worker):
        self.worker = worker

    def get_health(self):
        try:
            snap = self.worker._snapshot()
        except (TimeoutError, ValueError, RuntimeError):
            return {'connected': False}
        return {'connected': True, 'generation': snap.connection_generation}

    def get_state(self, arm):
        snap = self.worker._snapshot()
        side = {'A': 'left', 'B': 'right'}[arm]
        a = snap.arms[side]
        # Retain the device age rather than making duplicates fresh with envelope time.
        received = snap.host_receive_ns - (snap.controller_send_ns - a.controller_receive_ns)
        return ArmState(arm, a.positions_rad, a.velocities_rad_s, a.frame_serial,
                        a.mode, a.error_code, received)

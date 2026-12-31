"""Worker-local Reset task. Polls renew a dead-man lease, never issue points."""
import threading
import time
from .tianji_reset import reset_arms


class ResetJob:
    def __init__(self, motion, snapshot, preset):
        self.motion, self.snapshot, self.preset = motion, snapshot, preset
        self.done = self.total = 0
        self.released = False
        self.stop = threading.Event()
        self.result = {}
        self.deadline = time.monotonic()+2
        self.thread = threading.Thread(target=self.run, name='arm-reset',daemon=True)

    def cancelled(self):
        if time.monotonic()>self.deadline:
            self.stop.set()
        return self.stop.is_set()

    def run(self):
        try:
            self.result = reset_arms(self.motion,self.snapshot,self.preset,self)
        except Exception as exc:
            from robot_integration.motion.reset_feedback import fault_result
            self.result = fault_result(exc, self.released)

    def status(self,cancel=False):
        if cancel: self.stop.set()
        if not self.cancelled(): self.deadline=time.monotonic()+2
        active=self.thread.is_alive()
        return dict(active=active,done=self.done,total=self.total,released=self.released,
                    cancelling=self.stop.is_set(),**self.result)

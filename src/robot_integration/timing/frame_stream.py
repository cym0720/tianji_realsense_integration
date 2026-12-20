"""Read-only live controller frame events and bounded serial lookup."""
from collections import deque
import os
import select
import subprocess
import threading
import time

from .ssh_clock import clock_command


class FrameEvents:
    def __init__(self, capacity=4096):
        if type(capacity) is not int or capacity < 1:
            raise ValueError('capacity must be positive')
        self._capacity = capacity
        self._frames = {}
        self._order = deque()
        self._last_ns = -1
        self._lock = threading.Lock()

    def add(self, serial, controller_ns):
        if type(serial) is not int or not 0 <= serial <= 1_000_000 or type(controller_ns) is not int or controller_ns < 0:
            raise ValueError('invalid controller frame event')
        with self._lock:
            if controller_ns < self._last_ns:
                self._frames.clear()
                self._order.clear()
            self._last_ns = controller_ns
            if serial in self._frames:
                return  # Duplicate capture on loopback/physical interfaces.
            self._frames[serial] = controller_ns
            self._order.append(serial)
            if len(self._order) > self._capacity:
                del self._frames[self._order.popleft()]

    def get(self, serial):
        with self._lock:
            return self._frames.get(serial)

    def latest(self):
        with self._lock:
            if not self._order:
                return None
            serial = self._order[-1]
            return serial, self._frames[serial]


class FrameStream:
    """Temporary read-only SSH probe. Its caller must stop it before exit."""
    def __init__(self, events=None):
        self.events = events if events is not None else FrameEvents()
        self._process = None
        self._thread = None
        self._stop = threading.Event()
        self.last_error = None

    def start(self):
        if self._process is not None:
            raise RuntimeError('frame stream already started')
        cmd = clock_command()
        cmd[-1] = '/mnt/cym-tianji-startup/bin/frame_time_probe'
        self._process = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                         stderr=subprocess.DEVNULL, bufsize=0)
        self._stop.clear()
        self._thread = threading.Thread(target=self._read, name='controller-frame-times', daemon=True)
        self._thread.start()

    def _read(self):
        buffer = bytearray()
        try:
            while not self._stop.is_set():
                if not select.select([self._process.stdout], [], [], .2)[0]:
                    continue
                chunk = os.read(self._process.stdout.fileno(), 65536)
                if not chunk:
                    if not self._stop.is_set():
                        self.last_error = 'controller frame stream closed'
                    return
                buffer.extend(chunk)
                while b'\n' in buffer:
                    line, _, rest = buffer.partition(b'\n')
                    buffer[:] = rest
                    serial, stamp = map(int, line.split())
                    self.events.add(serial, stamp)
                if len(buffer) > 256:
                    raise ValueError('invalid controller frame stream')
        except Exception as exc:
            if not self._stop.is_set():
                self.last_error = str(exc)

    def stop(self):
        self._stop.set()
        if self._process is not None:
            self._process.terminate()
        if self._thread is not None:
            self._thread.join(timeout=3)
            if self._thread.is_alive():
                raise RuntimeError('frame reader did not stop')
            self._thread = None
        if self._process is not None:
            try:
                self._process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait()
            self._process.stdout.close()
            self._process = None

    def wait_ready(self, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.events.latest() is not None:
                return True
            if self._thread is not None and not self._thread.is_alive():
                return False
            time.sleep(.05)
        return False

"""A single authenticated SSH session for repeated clock exchanges."""
import os
import select
import shlex
import subprocess
import time

from .clock_alignment import ClockExchange

_REMOTE = '''import sys,time
for line in sys.stdin:
    receive = int(time.monotonic() * 1000000000)
    send = int(time.monotonic() * 1000000000)
    sys.stdout.write("%d %d\\n" % (receive, send))
    sys.stdout.flush()
'''


def clock_command():
    cmd = ['ssh', '-T', '-F', 'configs/robots/tianji/ssh_config', '-o', 'StrictHostKeyChecking=yes']
    master = os.environ.get('TIANJI_CLOCK_MASTER')
    if master:
        cmd.extend(['-S', master, '-o', 'BatchMode=yes'])
    known_hosts = os.environ.get('TIANJI_KNOWN_HOSTS')
    if known_hosts:
        cmd.extend(['-o', 'UserKnownHostsFile=' + known_hosts])
    cmd.extend(['tianji-controller', 'python3 -u -c ' + shlex.quote(_REMOTE)])
    return ['sshpass', '-e'] + cmd if os.environ.get('SSHPASS') else cmd


class SSHClockSession:
    def __init__(self):
        self.process = None
        self._buffer = bytearray()

    def open(self):
        if self.process is not None:
            raise RuntimeError('clock session already open')
        self.process = subprocess.Popen(clock_command(), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.DEVNULL, bufsize=0)

    def exchange(self, timeout_s=20, *, cancelled=None):
        process = self.process
        if process is None:
            raise RuntimeError('clock session is closed')
        t1 = time.monotonic_ns()
        process.stdin.write(b'ping\n')
        deadline = time.monotonic() + timeout_s
        while b'\n' not in self._buffer:
            remaining = deadline - time.monotonic()
            if cancelled is not None and cancelled():
                raise InterruptedError('controller clock exchange cancelled')
            if remaining <= 0:
                raise TimeoutError('controller clock reply timed out')
            wait = remaining if cancelled is None else min(remaining, .1)
            if not select.select([process.stdout], [], [], wait)[0]:
                continue
            chunk = os.read(process.stdout.fileno(), 256)
            if not chunk:
                raise RuntimeError('controller clock SSH session closed')
            self._buffer.extend(chunk)
            if len(self._buffer) > 256:
                raise RuntimeError('invalid controller clock reply')
        t4 = time.monotonic_ns()
        line, _, tail = self._buffer.partition(b'\n')
        self._buffer[:] = tail
        try:
            t2, t3 = map(int, line.split())
        except ValueError as exc:
            raise RuntimeError('invalid controller clock reply') from exc
        return ClockExchange(t1, t2, t3, t4)

    def close(self):
        process, self.process = self.process, None
        if process is not None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            process.stdin.close()
            process.stdout.close()
        self._buffer.clear()

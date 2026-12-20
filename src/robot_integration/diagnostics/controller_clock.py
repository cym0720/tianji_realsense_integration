"""Measure controller-to-host monotonic clock offset over one SSH session."""
import json
import os
import select
import shlex
import subprocess
import time

from robot_integration.timing.clock_alignment import ClockExchange, best_exchange, fit_clock_map

_REMOTE = '''import sys,time
for line in sys.stdin:
    receive = int(time.monotonic() * 1000000000)
    send = int(time.monotonic() * 1000000000)
    sys.stdout.write("%d %d\\n" % (receive, send))
    sys.stdout.flush()
'''


def measure_controller_clock(count=60):
    if type(count) is not int or not 1 <= count <= 1000:
        raise ValueError('invalid sample count')
    cmd = ['ssh', '-T', '-F', 'configs/robots/tianji/ssh_config',
           '-o', 'StrictHostKeyChecking=yes']
    known_hosts = os.environ.get('TIANJI_KNOWN_HOSTS')
    if known_hosts:
        cmd.extend(['-o', 'UserKnownHostsFile=' + known_hosts])
    cmd.extend(['tianji-controller', 'python3 -u -c ' + shlex.quote(_REMOTE)])
    if os.environ.get('SSHPASS'):
        cmd = ['sshpass', '-e'] + cmd
    samples = []
    process = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
    try:
        for _ in range(count):
            t1 = time.monotonic_ns()
            process.stdin.write(b'ping\n')
            if not select.select([process.stdout], [], [], 20)[0]:
                raise TimeoutError('controller clock reply timed out')
            line = process.stdout.readline()
            t4 = time.monotonic_ns()
            try:
                t2, t3 = map(int, line.split())
            except ValueError as exc:
                raise RuntimeError('invalid controller clock reply or SSH session failure') from exc
            samples.append(ClockExchange(t1, t2, t3, t4))
            time.sleep(.1)
        return samples
    finally:
        process.stdin.close()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main():
    samples = measure_controller_clock()
    best = best_exchange(samples)
    first, last = best_exchange(samples[1:11]), best_exchange(samples[-10:])
    mapping = fit_clock_map(samples[1:])
    holdout_map = fit_clock_map(samples[1:40])
    holdout = samples[40:]
    holdout_error = max(abs(holdout_map.to_host_ns((s.controller_receive_ns + s.controller_send_ns) // 2) -
                            (s.host_send_ns + s.host_receive_ns) // 2) for s in holdout)
    print(json.dumps({'samples': len(samples), 'offset_host_minus_controller_ns': best.offset_ns,
                      'network_round_trip_ms': best.network_rtt_ns / 1e6,
                      'conditional_uncertainty_ms': best.uncertainty_ns / 1e6,
                      'host_observed_at_monotonic_ns': best.host_receive_ns,
                      'offset_change_first_to_last_ms': (last.offset_ns - first.offset_ns) / 1e6,
                      'host_elapsed_s': (last.host_receive_ns - first.host_receive_ns) / 1e9,
                      'controller_origin_ns': mapping.controller_origin_ns,
                      'host_origin_ns': mapping.host_origin_ns,
                      'host_ns_per_controller_ns': mapping.host_ns_per_controller_ns,
                      'max_fit_residual_ms': mapping.max_fit_residual_ns / 1e6,
                      'fit_samples': mapping.samples_used,
                      'holdout_max_error_ms': holdout_error / 1e6,
                      'note': 'Midpoint estimate assumes nonnegative delays; network asymmetry and drift remain.'},
                     ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()

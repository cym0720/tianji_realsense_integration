"""Exercise the two deployment scripts without touching the controller.

Only paths are relocated. The vendor self-check, EtherCAT, and service manager
are replaced with fixture commands; no real SDK binary is loaded.
"""
from pathlib import Path
import os
import subprocess

import pytest


DEPLOY = Path(__file__).resolve().parents[1] / 'controller' / 'deploy'


@pytest.fixture
def boot(tmp_path):
    root = tmp_path
    bin_dir = root / 'commands'
    bin_dir.mkdir()
    run = root / 'run'
    run.mkdir()
    boot_id = root / 'boot_id'
    boot_id.write_text('boot-current\n')
    status = root / 'selfcheck_status'
    status.write_text('0\n')
    job_status = root / 'job_status'
    job_status.write_text('cym-tianji-startup stop/waiting\n')
    job_status_rc = root / 'job_status_rc'
    job_status_rc.write_text('0\n')

    def executable(path, body):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('#!/bin/sh\nset -eu\n' + body + '\n')
        path.chmod(0o700)

    executable(bin_dir / 'ps', "printf '4242\\n'")
    executable(bin_dir / 'ip', "printf 'inet 192.168.1.190/24\\n'")
    executable(bin_dir / 'ethercat', "i=0; while [ \"$i\" -lt 8 ]; do printf '%s 0:0 OP + simulated\\n' \"$i\"; i=$((i+1)); done")
    executable(bin_dir / 'logrotate', 'exit 0')
    executable(bin_dir / 'sleep', 'exit 0')
    executable(bin_dir / 'seq', 'exec /usr/bin/seq 1 4')
    executable(bin_dir / 'service', f'while IFS= read -r line; do printf "%s\\n" "$line"; done < "{job_status}"; IFS= read -r rc < "{job_status_rc}"; exit "$rc"')
    executable(bin_dir / 'timeout', '[ "$1 $2 $3" = "-k 5 240" ]; shift 3; exec /usr/bin/timeout -k 1 0.2 "$@"')
    executable(root / 'startup/bin/tianji_check', f'[ "$*" = "--boot-retry" ]; printf "check\\n" >> "{root}/checks"; IFS= read -r status < "{status}"; if [ "$status" = hang ]; then exec /bin/sleep 10; fi; exit "$status"')
    executable(root / 'drag/bin/button_drag_service', f'printf "%s\\n" "$*" > "{root}/worker_args"')
    (root / 'drag/etc').mkdir()
    (root / 'drag/etc/drag.env').write_text(
        'SOURCE_IP=192.0.2.1\nCONTROLLER_IP=192.0.2.2\nINTERFACE=fixture\n'
        'STALE_MS=50\nBUTTON_DRAG_ENABLED=0\n'
    )

    replacements = {
        'PATH=/usr/sbin:/usr/bin:/sbin:/bin': f'PATH="{bin_dir}":/usr/bin:/bin',
        '/mnt/cym-tianji-startup': str(root / 'startup'),
        '/mnt/cym-tianji-drag': str(root / 'drag'),
        '/proc/sys/kernel/random/boot_id': str(boot_id),
        '/var/lock/cym-tianji-startup.lock': str(run / 'startup.lock'),
        '/run/cym-tianji-startup.': str(run / 'cym-tianji-startup.'),
        '/opt/etherlab/bin/ethercat': str(bin_dir / 'ethercat'),
    }
    for name in ('run-startup', 'run-drag'):
        text = (DEPLOY / name).read_text()
        for old, new in replacements.items():
            text = text.replace(old, new)
        (root / name).write_text(text)

    def launch(script):
        completed = subprocess.run(
            ['/bin/sh', str(root / script)], capture_output=True, text=True,
            timeout=10, cwd=root, env={'PATH': os.defpath, 'LC_ALL': 'C'},
        )
        return completed.returncode

    return root, run / 'cym-tianji-startup.passed', launch


def test_successful_selfcheck_publishes_current_boot_and_launches_worker(boot):
    root, passed, launch = boot
    assert launch('run-startup') == 0
    assert passed.read_text() == 'boot-current\n'
    assert launch('run-startup') == 0
    assert (root / 'checks').read_text() == 'check\n'
    assert launch('run-drag') == 0
    args = (root / 'worker_args').read_text().split()
    assert '--no-button-drag' in args
    assert '--telemetry-hz' not in args  # old config uses the compiled default
    (root / 'worker_args').unlink()
    assert launch('run-drag') == 0  # process restart in the same boot
    assert (root / 'worker_args').exists()
    assert (root / 'checks').read_text() == 'check\n'


@pytest.mark.parametrize('rate', ['20', '200', '500', '1000', '30', ''])
def test_optional_telemetry_rate_is_forwarded_or_rejected_before_worker(boot, rate):
    root, _, launch = boot
    assert launch('run-startup') == 0
    with (root / 'drag/etc/drag.env').open('a') as config:
        config.write(f'TELEMETRY_HZ={rate}\n')
    if rate in ('20', '200', '500', '1000'):
        assert launch('run-drag') == 0
        args = (root / 'worker_args').read_text().split()
        assert args[args.index('--telemetry-hz') + 1] == rate
        assert '--no-button-drag' in args
    else:
        assert launch('run-drag') == 2
        assert not (root / 'worker_args').exists()


def test_failed_selfcheck_never_starts_worker_or_leaves_old_record(boot):
    root, passed, launch = boot
    passed.write_text('boot-previous\n')
    (root / 'selfcheck_status').write_text('4\n')
    assert launch('run-startup') == 4
    assert not passed.exists()
    assert launch('run-startup') != 0
    assert (root / 'checks').read_text() == 'check\n'
    assert launch('run-drag') != 0
    assert not (root / 'worker_args').exists()


def test_old_boot_record_does_not_start_worker(boot):
    root, passed, launch = boot
    assert launch('run-startup') == 0
    (root / 'boot_id').write_text('boot-next\n')
    assert passed.read_text() == 'boot-current\n'
    assert launch('run-startup') != 0
    assert launch('run-drag') != 0
    assert not (root / 'worker_args').exists()


def test_worker_does_not_start_until_selfcheck_job_stops(boot):
    root, passed, launch = boot
    assert launch('run-startup') == 0
    assert passed.exists()
    (root / 'job_status').write_text('cym-tianji-startup start/running\n')
    assert launch('run-drag') != 0
    assert not (root / 'worker_args').exists()


def test_selfcheck_timeout_never_publishes_pass_record(boot):
    root, passed, launch = boot
    (root / 'selfcheck_status').write_text('hang\n')
    assert launch('run-startup') == 124
    assert (root / 'checks').read_text() == 'check\n'
    assert not passed.exists()
    assert launch('run-drag') != 0
    assert not (root / 'worker_args').exists()


def test_worker_refuses_status_failed_even_if_output_looks_stopped(boot):
    root, passed, launch = boot
    assert launch('run-startup') == 0
    assert passed.exists()
    (root / 'job_status_rc').write_text('1\n')
    assert launch('run-drag') != 0
    assert not (root / 'worker_args').exists()


def test_worker_refuses_unrecognized_job_status(boot):
    root, passed, launch = boot
    assert launch('run-startup') == 0
    assert passed.exists()
    (root / 'job_status').write_text('other-job stop/waiting\n')
    assert launch('run-drag') != 0
    assert not (root / 'worker_args').exists()

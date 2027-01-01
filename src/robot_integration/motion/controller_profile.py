"""Verified controller contract shared by live F5 and the offline replay CLI."""
import configparser
import hashlib
import math
import subprocess

INI_HASH = 'bcd94dffae42f70f58744d0380fe9da131888727145c3855b24d3920b3581b47'
SERVICE_HASH = '2111d17b636bc16cfbdf3733463f1dac401df20c20a05212d55d43f12ffc8292'


def check_profile(velocity, acceleration, service_v, service_a):
    if (not math.isfinite(velocity) or velocity<=0 or velocity>service_v or
            not math.isfinite(acceleration) or acceleration<=0 or acceleration>service_a):
        raise ValueError('requested profile exceeds configured controller envelope')


def check_service(config, socket):
    cmd=['ssh','-F',str(config),'-S',str(socket),'-o','BatchMode=yes',
         '-o','StrictHostKeyChecking=yes','tianji-controller']
    subprocess.run(cmd[:-1]+['-O','check',cmd[-1]],check=True,capture_output=True,timeout=5)
    remote=('set -eu; p=$(pidof button_drag_service); test -n "$p"; '
            'sha256sum /proc/$p/exe /mnt/FUSION/Config/cfg/robot.ini; '
            'tr "\\0" " " < /proc/$p/cmdline')
    result=subprocess.run(cmd+[remote],check=True,capture_output=True,text=True,timeout=5).stdout
    lines=result.splitlines()
    if len(lines)<3 or lines[0].split()[0]!=SERVICE_HASH or lines[1].split()[0]!=INI_HASH:
        raise RuntimeError('controller binary or robot.ini does not match verified motion profile')
    args=lines[2].split()
    for flag,expected in (('--motion-speed-percent','40'),('--motion-accel-percent','33'),('--telemetry-monitor-port','5763')):
        if args.count(flag)!=1 or args[args.index(flag)+1]!=expected:
            raise RuntimeError('controller runtime motion settings do not match verified motion profile')


def installed_axes(raw):
    if hashlib.sha256(raw).hexdigest() != INI_HASH:
        raise ValueError('controller robot.ini identity mismatch')
    parser = configparser.ConfigParser()
    parser.read_string(raw.decode('ascii'))
    return [parser[f'R.A{arm}.L{joint}.BASIC'] for arm in range(2) for joint in range(7)]


def service_envelope(axes):
    # Same percentages as check_service; keep the existing 20% command margin.
    velocity = min(math.radians(axis.getfloat('VelMax')) for axis in axes) * .4 * .8
    acceleration = min(math.radians(axis.getfloat('AccMax')) for axis in axes) * .33 * .8
    return velocity, acceleration

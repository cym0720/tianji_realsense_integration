"""Replay one recorded F5 arm chunk through the controller shared service.

The caller must have the 5761 reader free and an existing verified SSH master
forwarding 5762. This entry point never starts another SDK owner.
"""
import argparse
import configparser
import hashlib
import json
import math
import socket
import subprocess
import time
from pathlib import Path

import numpy as np

from .policy_replay import plan_joint_replay
from .dynamic_reset import check_anchor, check_stationary, position_anchor
from .reset_feedback import advanced, serials, verify_open
from .reset_scene import ResetScene


INI_HASH = 'bcd94dffae42f70f58744d0380fe9da131888727145c3855b24d3920b3581b47'
SERVICE_HASH = '2111d17b636bc16cfbdf3733463f1dac401df20c20a05212d55d43f12ffc8292'


def positions(snap, field='positions_rad'):
    return np.asarray([x for side in ('left','right') for x in getattr(snap.arms[side],field)],dtype=float)


def check_profile(velocity, acceleration, service_v, service_a):
    if (not math.isfinite(velocity) or velocity<=0 or velocity>service_v or
            not math.isfinite(acceleration) or acceleration<=0 or acceleration>service_a):
        raise ValueError('requested profile exceeds configured controller envelope')


def wait_fresh_feedback(snapshot, previous, last_serials, generation, tolerance, timeout=.3):
    """Bound actual tracking error against the last emitted setpoint."""
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        snap=snapshot()
        if snap.connection_generation!=generation: raise RuntimeError('telemetry connection changed')
        verify_open(snap)
        if np.max(abs(positions(snap)-previous))>tolerance:
            raise RuntimeError('actual feedback exceeds configured tracking tolerance')
        seq=serials(snap)
        if advanced(seq,last_serials): return
        time.sleep(.005)
    raise TimeoutError('dual-arm feedback did not advance')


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
        raise RuntimeError('controller binary or robot.ini does not match replay candidate')
    args=lines[2].split()
    for flag,expected in (('--motion-speed-percent','40'),('--motion-accel-percent','33'),('--telemetry-monitor-port','5763')):
        if args.count(flag)!=1 or args[args.index(flag)+1]!=expected:
            raise RuntimeError('controller runtime motion settings do not match replay candidate')


def load_record(directory, index, ini):
    rows=[]
    with (directory/'records.jsonl').open() as f:
        for line in f: rows.append(json.loads(line))
    if not 0<=index<len(rows): raise ValueError('record index out of bounds')
    data=np.memmap(directory/'decoded.f64',mode='r',dtype='<f8').reshape(len(rows),50,16)
    raw=np.memmap(directory/'actions.f32',mode='r',dtype='<f4').reshape(len(rows),50,16)
    chunk=np.asarray(data[index,:10],dtype=float)
    if not np.isfinite(chunk).all() or not np.array_equal(chunk[:,:14],raw[index,:10,:14]):
        raise ValueError('recorded joint mapping is not the verified identity mapping')
    if not np.all(chunk[:,14:]==1000): raise ValueError('replay only supports unchanged open grippers')
    return rows[index],chunk,*read_limits(ini)


def read_limits(ini):
    raw_ini=ini.read_bytes()
    if hashlib.sha256(raw_ini).hexdigest()!=INI_HASH: raise ValueError('recorded controller ini identity mismatch')
    parser=configparser.ConfigParser();parser.read_string(raw_ini.decode('ascii'))
    lo=[]; hi=[]; velocity=[]; acceleration=[]
    for arm in range(2):
        for joint in range(7):
            s=parser[f'R.A{arm}.L{joint}.BASIC']
            lo.append(math.radians(float(s['LimitNeg'])));hi.append(math.radians(float(s['LimitPos'])))
            velocity.append(math.radians(float(s['VelMax']))*.4*.8)
            acceleration.append(math.radians(float(s['AccMax']))*.33*.8)
    return np.array(lo),np.array(hi),min(velocity),min(acceleration)


def main():
    from adapters.openrail.motion import MotionSession
    from robot_integration.controller_client import ControllerClient
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--record-dir',type=Path,required=True)
    p.add_argument('--index',type=int,default=0)
    p.add_argument('--ini',type=Path,required=True)
    p.add_argument('--model-xml',type=Path,required=True)
    p.add_argument('--ssh-config',type=Path,required=True)
    p.add_argument('--ssh-socket',type=Path,required=True)
    p.add_argument('--speed',type=float,default=.125)
    p.add_argument('--velocity-limit-rad-s',type=float,default=1.)
    p.add_argument('--acceleration-limit-rad-s2',type=float,default=2.)
    p.add_argument('--tracking-tolerance-rad',type=float,default=.05)
    p.add_argument('--execute',action='store_true')
    args=p.parse_args()
    row,chunk,lo,hi,service_v,service_a=load_record(args.record_dir,args.index,args.ini)
    velocity=args.velocity_limit_rad_s;acceleration=args.acceleration_limit_rad_s2
    check_profile(velocity,acceleration,service_v,service_a)
    if not args.execute:
        result=plan_joint_replay(row['obs'][:14],chunk[:,:14],raw_fps=25,speed=args.speed,period_s=.04,
                                 velocity_limit=velocity*.8,acceleration_limit=acceleration*.8,lower=lo,upper=hi)
        scene=ResetScene(args.model_xml)
        if not scene.validate([(None,result.collision_samples_rad)],lambda:False,endpoint_floor=False):
            raise RuntimeError('model path validation failed: '+scene.reason)
        print(json.dumps(dict(mode='offline', index=args.index, duration_s=result.duration_s,
                              peak_velocity_rad_s=result.peak_speed_rad_s,
                              peak_acceleration_rad_s2=result.peak_acceleration_rad_s2)))
        return
    check_service(args.ssh_config,args.ssh_socket)
    # The OpenRAIL worker retains 5761 even while Observe is paused. Reuse the
    # controller's same cached telemetry via a loopback-only monitor endpoint.
    with socket.socket() as local:
        local.bind(('127.0.0.1',0)); local_port=local.getsockname()[1]
    forward=f'127.0.0.1:{local_port}:127.0.0.1:5763'
    ssh=['ssh','-F',str(args.ssh_config),'-S',str(args.ssh_socket),'-o','BatchMode=yes',
         '-o','StrictHostKeyChecking=yes']
    subprocess.run(ssh+['-O','forward','-L',forward,'tianji-controller'],check=True,capture_output=True,timeout=5)
    reader=None
    motion=None
    try:
        reader=ControllerClient('127.0.0.1',local_port).start()
        def snapshot():
            snap=reader.get_snapshot(max_age_s=.3)
            if snap is None: raise TimeoutError('telemetry unavailable; release existing 5761 reader')
            for side in ('left','right'):
                if not snap.device_is_fresh('arms',side,300_000_000) or snap.arms[side].error_code:
                    raise RuntimeError(side+' arm feedback stale or faulted')
            return snap
        deadline=time.monotonic()+5
        while True:
            try: first=check_stationary(snapshot,positions,lambda:False,time);break
            except TimeoutError:
                if time.monotonic()>=deadline: raise
                time.sleep(.1)
        start=positions(first)
        if np.max(abs(start-np.asarray(row['obs'][:14])))>.002:
            raise ValueError('live pose differs from the recorded action start by more than .002 rad')
        plan=plan_joint_replay(start,chunk[:,:14],raw_fps=25,speed=args.speed,period_s=.04,
                               velocity_limit=velocity*.8,acceleration_limit=acceleration*.8,lower=lo,upper=hi)
        scene=ResetScene(args.model_xml)
        if not scene.validate([(None,plan.collision_samples_rad)],lambda:False,endpoint_floor=False):
            raise RuntimeError('model path validation failed: '+scene.reason)
        fresh=check_stationary(snapshot,positions,lambda:False,time)
        check_anchor(first,fresh,positions,lambda:False)
        verify_open(fresh)
        profile={'speed_deg_s':math.degrees(velocity),'accel_deg_s2':math.degrees(acceleration)}
        motion=MotionSession(snapshot,enabled=True,profiles={'policy':profile,'reset':profile},
                             max_delta_rad=args.tracking_tolerance_rad)
        guard=lambda read: position_anchor(fresh,read,positions,lambda:False,time)
        motion.send(start,planned=True,start_guard=guard)
        generation=fresh.connection_generation
        for index,q in enumerate(plan.positions_rad[1:],1):
            anchor=snapshot()
            if anchor.connection_generation!=generation: raise RuntimeError('telemetry connection changed')
            seq=serials(anchor)
            time.sleep(.04)
            wait_fresh_feedback(snapshot,motion._last_target,seq,generation,args.tracking_tolerance_rad)
            motion.send(q,planned=True)
        final=snapshot();motion.finish()
        last=serials(final);stable=0;deadline=time.monotonic()+3
        while time.monotonic()<deadline:
            time.sleep(.02);snap=snapshot();seq=serials(snap)
            if snap.connection_generation!=generation: raise RuntimeError('feedback generation changed')
            if not advanced(seq,last): continue
            last=seq
            ok=np.max(abs(positions(snap)-plan.positions_rad[-1]))<=.002 and np.max(abs(positions(snap,'velocities_rad_s')))<=.005
            stable=stable+1 if ok else 0
            if stable>=3:
                print(json.dumps(dict(mode='live',arrived=True,index=args.index,duration_s=plan.duration_s,
                                      max_final_error_rad=float(np.max(abs(positions(snap)-plan.positions_rad[-1]))))))
                return
        raise TimeoutError('no consecutive settled feedback at final waypoint')
    finally:
        try:
            if motion is not None: motion.close()
        finally:
            try:
                if reader is not None: reader.close()
            finally:
                subprocess.run(ssh+['-O','cancel','-L',forward,'tianji-controller'],capture_output=True,timeout=5)


if __name__=='__main__': main()

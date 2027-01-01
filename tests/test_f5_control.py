import io
import math
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from adapters.openrail import box600_scheduler_backend as backend
from adapters.openrail.box600_vla import bind
from adapters.openrail.motion import MotionSession
from robot_integration.motion import f5_control as ctl
from robot_integration.motion.dynamic_reset import preset
from test_box600_scheduler_backend import fixture
from test_openrail_motion import FakeClient


def test_control_requires_new_reply_and_stop_invalidates(monkeypatch):
    cfg, obs = fixture()
    cfg['execution_steps'] = 10
    for g in cfg['grippers'].values(): g.update(raw=[0,1000], meters=[0,.095])
    events = []
    robot = NS(prepare_f5=lambda: None, begin_f5=lambda *args: events.append(args),
               f5_progress=lambda: dict(running=False, released=True))
    v = NS(robot=robot, is_control_thread_running=False, is_observe_thread_running=False,
           is_inference_thread_running=False, config=NS(vision=NS(history_frame=False)),
           realtime_data_manager=NS(update_action_chunk_fitted=lambda *args: pytest.fail('double fit')),
           _process_data=lambda f: (dict(type='vla_obs', ref_timestamp=f['ref_timestamp'],loc_timestamp=1.), {}),
           start_control=lambda: pytest.fail('second timer'), stop_control=lambda: setattr(v,'is_control_thread_running',False),
           start_inference=lambda: setattr(v,'is_inference_thread_running',True),
           stop_inference=lambda: setattr(v,'is_inference_thread_running',False))
    raw = np.tile(np.array([.01]*14+[.095,.095], dtype='<f4'),(50,1))
    monkeypatch.setattr(backend,'read_exact',lambda *_:raw.tobytes())
    bind(v,cfg,NS(stdin=io.BytesIO(),stdout=None),seed=2,window=True)
    v.is_observe_thread_running = True
    v.start_inference()
    with pytest.raises(RuntimeError): v.start_control()
    obs['ref_timestamp'] = time.monotonic_ns()
    assert v._request_inference(v._process_data(obs)[0]) is None
    assert not events
    raw[0, 4] = .25
    obs['ref_timestamp'] = time.monotonic_ns()
    assert v._request_inference(v._process_data(obs)[0]) is None
    assert v._box600_binding['rejected'] and not v._box600_binding['latest']
    with pytest.raises(RuntimeError): v.start_control()
    raw[0, 4] = .01
    obs['ref_timestamp'] = time.monotonic_ns()
    assert v._request_inference(v._process_data(obs)[0]) is None
    v.start_control()
    assert len(events)==1 and events[0][2].shape==(10,16)
    assert v.is_control_thread_running
    v.stop_control()
    with pytest.raises(RuntimeError): v.start_control()


@pytest.mark.parametrize('mode',['arrive','stop','expired','grip','collision','heartbeat'])
def test_window_no_hardware(monkeypatch,mode):
    seq = 0
    FakeClient.instances.clear()
    def snap():
        nonlocal seq
        seq += 1
        def arm(label):
            q = (0.,)*7
            if FakeClient.instances:
                for c in reversed(FakeClient.instances[-1].commands):
                    if isinstance(c,dict):
                        q=c[label]
                        break
            return NS(mode=1,frame_serial=seq,positions_rad=tuple(q),velocities_rad_s=(0.,)*7)
        return NS(connection_generation=1, arms=dict(left=arm('A'),right=arm('B')),
                  gripper_is_usable=lambda *_:True,grippers={s:NS(position_raw=1000) for s in ('left','right')})
    cfg = preset(np.zeros(14),[[-1,1]]*14,'fixture','fixture')
    geometry = NS(validate=lambda *a,**k:mode!='collision',reason='contact')
    monkeypatch.setattr(ctl,'scene',lambda _:geometry)
    profile = dict(speed_deg_s=math.degrees(1.),accel_deg_s2=math.degrees(2.))
    q=np.ones((10,16));q[:,:14]=np.arange(1,11)[:,None]*.002
    if mode=='grip': q[3,15]=.9
    with_session = MotionSession(snap,enabled=True,client_factory=FakeClient,
                                 profiles=dict(policy=profile,reset=profile))
    try:
        ref=time.monotonic_ns()-(ctl.MAX_AGE if mode=='expired' else 0)
        job=ctl.Window(with_session,snap,cfg,ref,np.zeros(14),q)
        job.thread.start()
        while job.thread.is_alive():
            if mode!='heartbeat': job.status()
            if mode=='stop' and job.result['sent']>=2: job.stop()
            time.sleep(.025)
        assert job.result['released']
        if mode in ('expired','grip','collision'):
            assert not FakeClient.instances and job.result['error']
        else:
            assert len(FakeClient.instances)==1
            log=FakeClient.instances[-1].commands
            assert log[-1]=='finish' and log.count('finish')==1
            if mode=='arrive':
                assert job.result['arrived'] and job.result['sent']==80
            else:
                assert job.result['cancelled'] and job.result['sent']<80
    finally:
        with_session.close()

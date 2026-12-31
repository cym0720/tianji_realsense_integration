import time
from types import SimpleNamespace as NS
import pytest
from adapters.openrail.reset_job import ResetJob
from adapters.openrail.motion import MotionSession
from test_openrail_motion import FakeClient

@pytest.mark.parametrize('mode',['cancel','finish','lease','fault'])
def test_worker_reset(mode):
    serial=0
    def snap():
        nonlocal serial
        serial+=1
        a=NS(positions_rad=(0.,)*7,velocities_rad_s=(0.,)*7,frame_serial=serial)
        return NS(connection_generation=1,arms={'left':a,'right':a})
    m=MotionSession(snap,enabled=True,client_factory=FakeClient)
    p=dict(mapping_source='test',limits_source='test',route_source='test',lower_rad=[-1]*14,upper_rad=[1]*14,start_rad=[0]*14,start_tolerance_rad=[.01]*14,waypoints_rad=[],target_rad=[.0001]*14,durations_s=[.25 if mode=='finish' else 12])
    job=ResetJob(m,snap,p);job.thread.start()
    try:
        for _ in range(100):
            if job.done or not job.thread.is_alive():break
            time.sleep(.02)
        assert job.done>0
        c=FakeClient.instances[-1]
        if mode=='fault': c.fail=True
        if mode=='cancel':assert job.status(True)['cancelling']
        job.thread.join(4)
        r=job.status();assert not r['active']
        if mode=='fault':
            assert r['error'] and not r['released'] and c.commands[-1]=='close'
        else:
            assert r['released'] and c.commands[-1]=='finish'
            if mode=='finish':assert r['arrived']
            else:assert r['stopped'] and r['done']<r['total']
    finally:
        if mode=='fault':
            with pytest.raises(RuntimeError):m.close()
        else:m.close()

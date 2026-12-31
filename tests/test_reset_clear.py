"""Clear only the known local fault, with no motion on either side of the RPC."""
import asyncio
import threading
from types import SimpleNamespace as NS
import pytest
from robot_integration.motion.reset_feedback import (
    confirm_clear, fault_result, TrackingFault, StartMismatch)
from robot_integration.information.openrail_workspace import clear_fault


def test_only_known_outcomes():
    assert 'clear_id' not in fault_result(TrackingFault('x'), False)
    assert 'clear_id' not in fault_result(TimeoutError('END'), True)
    assert 'clear_id' not in fault_result(RuntimeError('Reset tracking error'), True)
    assert fault_result(StartMismatch('start'), False)['clear_id']


@pytest.mark.parametrize('mode', ['ok','wrong','active','unknown','connected','fault','moving','drag','frozen','reconnect'])
def test_recheck(mode):
    clock=NS(t=0.)
    clock.monotonic=lambda:clock.t
    def sleep(dt):clock.t+=dt
    clock.sleep=sleep
    def snap():
        clock.n+=1
        arms={side:NS(frame_serial=0 if side=='right' and mode=='frozen' else clock.n,
                      velocities_rad_s=[.01 if mode=='moving' else 0.]*7,
                      mode=3 if mode=='drag' else 0,error_code=int(mode=='fault'))
              for side in ('left','right')}
        return NS(arms=arms,connection_generation=clock.n if mode=='reconnect' else 1)
    clock.n=0
    job=NS(thread=NS(is_alive=lambda: mode=='active'),snapshot=snap,
           motion=NS(_lock=threading.Lock(),_client=1 if mode=='connected' else None,
                     _failure=1 if mode=='unknown' else None),result=fault_result(TrackingFault('x'),True))
    key=job.result['clear_id']
    if mode=='ok':assert confirm_clear(job,key,clock)==dict(cleared=key, frames=(3,3))
    else:
        with pytest.raises((RuntimeError,TimeoutError)):
            confirm_clear(job,'stale' if mode=='wrong' else key,clock)


def test_ack_requires_matching_worker_and_idle_page():
    pytest.importorskip('fastapi')
    from fastapi import HTTPException
    from adapters.openrail.field_control import NativeControls
    async def run():
        calls=[]
        def ack(token):
            calls.append(token)
            return dict(cleared=token,frames=[3,3])
        robot=NS(clear_reset_fault=ack)
        v=NS(is_observe_thread_running=True,is_inference_thread_running=False,is_control_thread_running=False)
        state=NS(running=True,stopping=False,ws_clients={1},ws_lock=threading.Lock(),robot=robot)
        server=NS(client_state=state,reset_resume_lock=asyncio.Lock(),_require_runtime=lambda name:(v,robot))
        c=NativeControls(server,None,None,False)
        c.fault='hold';c.clear_id='this'
        with pytest.raises(HTTPException):await clear_fault(server,c,'old')
        state.ws_clients.add(2)
        with pytest.raises(HTTPException):await clear_fault(server,c,'this')
        state.ws_clients.remove(2)
        c.changing=True
        with pytest.raises(HTTPException):await clear_fault(server,c,'this')
        c.changing=False
        assert c.fault and not calls
        await clear_fault(server,c,'this')
        assert not c.fault and not c.clear_id and calls==['this']
        with pytest.raises(HTTPException):await clear_fault(server,c,'this')
    asyncio.run(run())

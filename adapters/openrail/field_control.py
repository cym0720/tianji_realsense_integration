"""Gate native OpenRAIL controls; no additional routes or command sockets."""
import asyncio
import hashlib
import numpy as np
import yaml
from .pi05_box600 import load_reset,finite


def permissions(bundle, config, contract, ini_hash):
    preset=load_reset(bundle/'reset-20261218_183528_a3ddb858eb')
    if preset['sha256']!='0d31c3a0b50ad92b7a88d3a17e4d1e6a87454a8ee874563a94051bdd1d1eb482':
        raise ValueError('F5 trajectory identity changed')
    target=finite(preset['joints_rad'],(14,))
    path=config/'field-review.local.yaml'
    if not path.exists(): return target,None,False
    review=yaml.safe_load(path.read_text())
    def source(name):
        text=review.get(name)
        if not isinstance(text,str) or not text.strip(): raise ValueError(name)
        return text
    if (review.get('controller_sha256')!=ini_hash or review.get('trajectory_sha256')!=preset['sha256'] or
        review.get('mapping_sha256')!=hashlib.sha256((config/'f5-registers.yaml').read_bytes()).hexdigest()):
        raise ValueError('现场审查与部署不一致')
    zero=source('installed_zero_evidence')
    route=None
    if 'route' in review:
        r=review['route']
        limits=np.array(contract['joints']['limits_rad'])
        tolerance=finite(r['start_tolerance_rad'],(14,))
        if np.any(tolerance<0) or np.any(tolerance>.01): raise ValueError('start corridor too wide')
        route=dict(mapping_source=zero,limits_source=ini_hash,route_source=source('collision_review'),
                   lower_rad=limits[:,0].tolist(),upper_rad=limits[:,1].tolist(),target_rad=target.tolist(),
                   start_rad=r['start_rad'],start_tolerance_rad=tolerance.tolist(),
                   waypoints_rad=r['waypoints_rad'],durations_s=r['durations_s'])
    policy=review.get('policy') is True
    if policy:
        for arm in ('left','right'): source(arm+'_closed_zero_open_1000_evidence')
        source('f5_scene_and_first_step_review')
    return target,route,policy


class NativeControls:
    def __init__(self,server,target,route,policy):
        self.server,self.target,self.route,self.policy=server,target,route,policy
        self.task=None
        self.fault=None
        self.cancel=asyncio.Event()
        server._client_control_reset=self.reset
        self.owner=None
        server._bg_toggle_control_and_broadcast=self.control

    @property
    def busy(self): return self.task is not None and not self.task.done()

    async def message(self,v,text):
        print(text,flush=True)
        await self.server._broadcast_to_web({'type':'status','data':self.server._status_payload(v,text,paused=False)})

    def connected(self):
        state=self.server.client_state
        with state.ws_lock:
            return self.owner is not None and self.owner in state.ws_clients

    def claim_page(self):
        state=self.server.client_state
        with state.ws_lock:
            if len(state.ws_clients)!=1: return False
            self.owner=next(iter(state.ws_clients))
            return True

    async def control(self,v):
        requested_stop=v.is_control_thread_running
        if not requested_stop:
            if not self.claim_page():
                await self.message(v,'需要单一在线操作页面');return
            if self.busy or self.fault or not self.policy: return
            try:
                await asyncio.to_thread(v.robot.check_policy_start,self.target.tolist())
            except Exception as exc:
                await self.message(v,'Control 拒绝: '+str(exc));return
        async with self.server.reset_resume_lock:
            if self.busy or self.fault: return
            stopping=v.is_control_thread_running
            if stopping!=requested_stop or (not stopping and not self.connected()): return
            try:
                if stopping:
                    await asyncio.to_thread(self.server._stop_control,v)
                else:
                    if not self.policy or not v.is_observe_thread_running or not v.is_inference_thread_running: return
                    await asyncio.to_thread(self.server._start_control,v)
            except Exception as exc:
                if stopping: self.fault=str(exc)
                await self.message(v,'Control 未确认: '+str(exc));return
            await self.message(v,'Control 已停止并释放' if stopping else 'Control 已启动')

    async def reset(self,req):
        from fastapi import HTTPException
        s=self.server
        v,robot=s._require_runtime('reset')
        if req and any(k!='source' and val is not None for k,val in vars(req).items()):
            raise HTTPException(400,'只接受已审核的默认回位')
        if self.busy or self.fault or not self.route or v.is_control_thread_running or v.is_inference_thread_running:
            raise HTTPException(409,'Reset 未授权、故障或策略未停')
        if not self.claim_page(): raise HTTPException(409,'需要单一在线操作页面')
        self.cancel.clear()
        await asyncio.to_thread(v.stop_control)
        await asyncio.to_thread(v.reset)
        self.task=asyncio.create_task(self.monitor(v,robot))
        return {'status':'ok','command':'reset','arrived':False}

    async def monitor(self,v,robot):
        try:
            state=await asyncio.to_thread(robot.reset_robot,mode='default')
            notice=0
            while state['active']:
                if notice%20==0:
                    await self.message(v,f"Reset {state['done']}/{state['total']}，Stop 取消")
                await asyncio.sleep(.1)
                if not self.connected(): self.cancel.set()
                state=await asyncio.to_thread(robot.reset_progress,self.cancel.is_set())
                notice+=1
            if state.get('error') or not state.get('released') or not (state.get('arrived') or state.get('stopped')):
                raise RuntimeError(state.get('error','停止或释放未确认'))
            await self.message(v,'Reset 到位并释放' if state.get('arrived') else 'Reset 已取消、停稳并释放')
        except Exception as exc:
            self.fault=str(exc)
            await self.message(v,'Reset 故障，禁止继续: '+self.fault)

"""Gate native OpenRAIL controls; no additional routes or command sockets."""
import asyncio
import hashlib
import numpy as np
import yaml
from pathlib import Path
from .pi05_box600 import finite, load_contract

F5_SHA256 = 'be5a4376b922c40f3438ed4ab9b693ea1716e272de9ee3fd27a03273426734fe'


def reference(model):
    path = model/'offline/F5_002.npz'
    if hashlib.sha256(path.read_bytes()).hexdigest() != F5_SHA256:
        raise ValueError('F5 validation sample identity changed')
    return path


def reference_target(bundle, contract):
    model = Path((bundle/'checked-model-path').read_text().strip())
    with np.load(reference(model), allow_pickle=False) as sample:
        state = finite(sample['state'], (16,))
    _, order, signs, zeros, limits, _, _ = load_contract(contract)
    target = np.empty(14)
    target[order] = (state[:14] - zeros) * signs
    if np.any(target < limits[:, 0]) or np.any(target > limits[:, 1]):
        raise ValueError('F5 reference outside installed limits')
    return target


def candidate_plan(name, contract, bundle, config, ini_hash):
    from types import SimpleNamespace
    from robot_integration.motion.f5_reset import load_candidate
    from .motion_limits import bounds
    from .motion import MotionSession
    from .tianji_reset import route
    candidate = load_candidate(config, name, ini_hash, F5_SHA256)
    target = reference_target(bundle, contract)
    limits = contract['joints']['limits_rad']
    plan = candidate.plan(target, limits)
    profile = SimpleNamespace(bounds={'reset':bounds(contract['motion_profiles']['reset'])},
                              _MIN_SEND_INTERVAL_S=MotionSession._MIN_SEND_INTERVAL_S)
    segments = route(plan, candidate.start, profile, asynchronous=True)
    points = np.vstack([candidate.start, *(q[1:] for _,q in segments)])
    print(f'F5 {name} 固定快照，非自动跟随；轨迹 ID: {candidate.digest}')
    for label, q in zip(('起点','途经1','途经2','终点'), [candidate.start,*candidate.waypoints,target]):
        print(label, '左7/右7 (deg)', np.round(np.degrees(q),3).tolist())
    print('时长(s)', candidate.durations, '含起点采样数', len(points), '最大单步(deg)',
          round(float(np.abs(np.degrees(np.diff(points,axis=0))).max()),6), flush=True)
    return target, plan


def permissions(bundle, config, contract, ini_hash):
    target=reference_target(bundle,contract)
    path=config/'field-review.local.yaml'
    if not path.exists(): return target,None,False
    review=yaml.safe_load(path.read_text())
    def source(name):
        text=review.get(name)
        if not isinstance(text,str) or not text.strip(): raise ValueError(name)
        return text
    if (review.get('controller_sha256')!=ini_hash or review.get('f5_reference_sha256')!=F5_SHA256 or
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
        self.preparing=False
        self.fault=None
        self.clear_id=None
        self.notice = ''
        self.changing = False
        self.cancel=asyncio.Event()
        server._client_control_reset=self.reset
        self.owner=None
        self.policy_epoch=0
        self.start_pending=False
        server._bg_toggle_control_and_broadcast=self.control

    @property
    def busy(self): return self.preparing or (self.task is not None and not self.task.done())

    async def message(self,v,text):
        self.notice = text
        print(text,flush=True)
        await self.server._broadcast_to_web({'type':'status','data':self.server._status_payload(v,text,paused=False)})

    def connected(self):
        state=self.server.client_state
        with state.ws_lock:
            return len(state.ws_clients) == 1 and self.owner is not None and self.owner in state.ws_clients

    def claim_page(self):
        state=self.server.client_state
        with state.ws_lock:
            if len(state.ws_clients)!=1: return False
            self.owner=next(iter(state.ws_clients))
            return True

    async def control(self,v):
        if not hasattr(self, 'verify_window'):
            return await self._toggle(v, self.policy_epoch)
        if self.start_pending or v.is_control_thread_running:
            return
        self.start_pending=True
        try:
            await self._toggle(v, self.policy_epoch)
        finally:
            self.start_pending=False

    async def _toggle(self,v,epoch):
        requested_stop=v.is_control_thread_running
        if not requested_stop:
            if not self.claim_page():
                await self.message(v,'需要单一在线操作页面');return
            if self.busy or self.fault or not self.policy: return
            try:
                if hasattr(self, 'verify_window'):
                    await asyncio.to_thread(self.verify_window)
                await asyncio.to_thread(v.robot.check_policy_start,self.target.tolist())
            except Exception as exc:
                await self.message(v,'Control 拒绝: '+str(exc));return
        async with self.server.reset_resume_lock:
            if self.busy or self.fault: return
            stopping=v.is_control_thread_running
            if epoch!=self.policy_epoch or stopping!=requested_stop or (not stopping and not self.connected()): return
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

    async def poll_window(self, v):
        async with self.server.reset_resume_lock:
            if not v.is_control_thread_running:
                return
            try:
                if not self.connected() or not v.is_observe_thread_running or not v.is_inference_thread_running:
                    raise RuntimeError('单页会话或观测/推理中断')
                result = await asyncio.to_thread(v.robot.f5_progress)
                v._box600_binding['window'] = result
                if result['running']:
                    return
                await asyncio.to_thread(v.stop_control)
                if not (result.get('arrived') and result.get('released')):
                    raise RuntimeError(result.get('error') or result.get('cancelled') or '到位未确认')
                self.notice = f"Control 到位并释放，末端关节最大误差 {result['max_final_error_rad']:.7f} rad"
                print('F5_CONTROL', result, flush=True)
            except Exception as exc:
                try:
                    await asyncio.to_thread(v.stop_control)
                except Exception as stop_error:
                    self.fault = 'Control 释放未确认: ' + str(stop_error)
                self.notice = self.fault or ('Control 已停止: ' + str(exc))
                print(self.notice, flush=True)

    async def reset(self,req):
        from fastapi import HTTPException
        s=self.server
        v,robot=s._require_runtime('reset')
        if self.route and self.route.get('f5_route_id') and getattr(req, 'source', None) != self.route['f5_route_id']:
            raise HTTPException(409, '请刷新页面并使用本次 F5 Reset 按钮')
        if req and any(k!='source' and val is not None for k,val in vars(req).items()):
            raise HTTPException(400,'只接受默认回位，不允许额外目标')
        if (self.busy or self.changing or self.fault or not self.route or not v.is_observe_thread_running
                or not s.client_state.running or s.client_state.stopping
                or v.is_control_thread_running or v.is_inference_thread_running):
            raise HTTPException(409,'Reset 未授权、故障或策略未停')
        if not self.claim_page(): raise HTTPException(409,'需要单一在线操作页面')
        self.cancel.clear()
        self.preparing=True
        try:
            await asyncio.to_thread(v.stop_control)
            await asyncio.to_thread(v.reset)
            if self.cancel.is_set() or not self.connected():
                await self.message(v,'Reset 已取消，未申请控制权')
                return {'status':'ok','command':'reset','cancelled':True,'arrived':False}
            self.task=asyncio.create_task(self.monitor(v,robot))
        finally:
            self.preparing=False
        return {'status':'ok','command':'reset','arrived':False}

    async def monitor(self,v,robot):
        try:
            if self.cancel.is_set() or not self.connected():
                await self.message(v,'Reset 已取消，未申请控制权')
                return
            state=await asyncio.to_thread(robot.reset_robot,mode='default')
            notice=0
            while state['active']:
                if notice%20==0:
                    await self.message(v, f"Reset {state['done']}/{state['total']}，Stop 取消" if state['total'] else '正在从实姿规划并检查回位路径，Stop 取消')
                await asyncio.sleep(.1)
                if not self.connected(): self.cancel.set()
                state=await asyncio.to_thread(robot.reset_progress,self.cancel.is_set())
                notice+=1
            if state.get('started') is False and not state.get('error'):
                await self.message(v,'Reset 已在目标停稳，未下发' if state.get('arrived') else 'Reset 已取消，未下发')
                return
            if state.get('error') or not state.get('released') or not (state.get('arrived') or state.get('stopped')):
                self.clear_id = state.get('clear_id')
                raise RuntimeError(state.get('error','停止或释放未确认'))
            await self.message(v,'Reset 到位并释放' if state.get('arrived') else 'Reset 已取消、停稳并释放')
        except Exception as exc:
            self.fault=str(exc)
            await self.message(v,'Reset 故障，禁止继续: '+self.fault)

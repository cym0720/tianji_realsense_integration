"""Nominal Marvin/AG160-95 geometry. Coordinates in metres in the model frame.
Checks sampled self contacts, configured boxes and the lower envelope of each
arm. This is not perception of unmodelled objects, cables or people.
"""
import hashlib
import json
from pathlib import Path

import numpy as np

from .reset_feedback import StartMismatch


def settings():
    path = Path(__file__).resolve().parents[3]/'configs/robots/tianji/reset-workspace.json'
    return json.loads(path.read_text())


def model_hash(root):
    h = hashlib.sha256()
    files = [root/'robot.xml', root/'include.xml']
    files.extend(sorted(p for name in ('assets','ag160_95') for p in (root/name).rglob('*') if p.is_file()))
    for p in files:
        h.update(p.relative_to(root).as_posix().encode()+b'\0'+hashlib.sha256(p.read_bytes()).digest())
    return h.hexdigest()


class ResetScene:
    def __init__(self, xml):
        import mujoco as mj
        cfg = settings()
        path = Path(xml).resolve()
        if path.name != 'robot.xml' or model_hash(path.parent) != cfg['model_sha256']:
            raise ValueError('回位装配模型不匹配')
        spec = mj.MjSpec.from_file(str(path))
        # The supplied XML gives arm links contype=0, so default collision
        # detection misses arm-vs-arm pairs. Preserve existing pairs and add
        # links against torso, tools and non-neighbours. Base/link1 and the
        # assembled wrist (links 5/7) have overlapping convex hulls.
        arms = [g for g in spec.geoms if (g.contype,g.conaffinity) == (0,17)]
        if len(arms) != 16:
            raise ValueError('装配模型的双臂碰撞几何不匹配')
        for i,g in enumerate(arms):
            g.contype = 1 << (5+i)
            g.conaffinity |= 4 | 8
            for j in range(len(arms)):
                if i//8 != j//8 or (abs(i-j)>1 and {i%8,j%8} != {5,7}):
                    g.conaffinity |= 1 << (5+j)
        for box in cfg['obstacles_m']:
            spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_BOX, pos=box['center'],
                                    size=box['half_size'], contype=1, conaffinity=31)
        self.mj, self.m = mj, spec.compile()
        m = self.m
        self.d = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, self.d, 0)
        mj.mj_forward(m, self.d)
        sides = ('left','right')
        self.idx = np.array([m.joint(f'robot_{s}_arm_dof_joint{j}').qposadr[0]
                             for s in sides for j in range(1,8)])
        self.sites = [m.site(f'robot_{s}_gripper_tcp').id for s in sides]
        for s in sides:
            pads = [self.d.site(f'robot_{s}_gripper_{p}_pad_center').xpos for p in sides]
            if abs(np.linalg.norm(pads[0]-pads[1])-.095) > .0001:
                raise ValueError('模型夹爪开度与全开实机不匹配')
        self.low, self.high = np.array([cfg['tcp_min_m'],cfg['tcp_max_m']])
        self.lift = cfg['lift_tcp_z_m']
        self.ground = cfg['min_mesh_z_m']
        # Include the visual wrist camera and fingers, not just the TCP.
        self.parts = []
        for side in sides:
            first = m.body(f'robot_{side}_arm_link1').id
            last = m.body(f'{side}_D405').id
            ids = np.flatnonzero((m.geom_bodyid >= first) & (m.geom_bodyid <= last))
            self.parts.append(ids)
        self.reason = ''
        self.minimum = None

    def update(self, q):
        self.d.qpos[self.idx] = q
        self.mj.mj_fwdPosition(self.m, self.d)
        return self.d.site_xpos[self.sites] * [[1,1,1],[1,-1,1]]

    def bottom(self, ids):
        # Bound each geometry with its local box; refine the lowest meshes exactly.
        m, d = self.m, self.d
        z = d.geom_xpos[ids,2]
        r = d.geom_xmat[ids,6:9]
        boxes = m.geom_aabb[ids]
        bound = z + (boxes[:,:3]*r - boxes[:,3:]*abs(r)).sum(axis=1)
        low = np.inf
        for j in bound.argsort():
            if bound[j] >= low: break
            i = ids[j]
            if m.geom_type[i] == self.mj.mjtGeom.mjGEOM_MESH:
                k = m.geom_dataid[i]
                start = m.mesh_vertadr[k]
                vertices = m.mesh_vert[start:start+m.mesh_vertnum[k]]
                low = min(low, z[j]+np.einsum('ij,j->i',vertices,r[j]).min())
            else:
                low = bound[j]
        return low

    def validate(self, segments, cancelled, *, endpoint_floor=True):
        points = np.vstack([segments[0][1][0], *(qs[1:] for _,qs in segments)])
        self.reason = ''
        limits = self.m.jnt_range[self.idx]
        if np.any(points < limits[:,0]) or np.any(points > limits[:,1]):
            raise StartMismatch('回位超出装配模型关节范围，未下发')
        ends = []
        for q in (points[0],points[-1]):
            self.update(q)
            ends.append([self.bottom(ids) for ids in self.parts])
        floor = (np.maximum(self.ground, np.min(ends,axis=0)) if endpoint_floor
                 else np.full(2, self.ground))
        self.minimum = np.full(2,np.inf)
        for i,q in enumerate(points):
            if cancelled(): return False
            tcp = self.update(q)
            if not np.isfinite(tcp).all() or np.any(tcp < self.low) or np.any(tcp > self.high):
                self.reason = f'第{i}点 TCP 越出配置工作区'
                return False
            if self.d.ncon:
                self.reason = f'第{i}点模型接触 {self.d.contact[0].geom.tolist()}'
                return False
            low = np.array([self.bottom(ids) for ids in self.parts])
            self.minimum = np.minimum(self.minimum,low)
            if not np.isfinite(low).all() or np.any(low < floor-1e-9):
                self.reason = f'第{i}点低于两端最低包络或配置平面'
                return False
        return True

    def raised(self, start, end, lo, hi, cancelled):
        """Optimise two interior knots. The coarse constraints are never execution approval."""
        from scipy.optimize import least_squares
        line = np.linspace(start,end,4)[1:3]
        fractions = np.arange(1,12)/12
        weights = np.maximum(0,1-abs(fractions[:,None]*3-np.arange(1,3)))
        base = start+fractions[:,None]*(end-start)
        lower = np.tile(self.low + [.01,.035,0.], (len(base),2,1))
        ramp = np.minimum(1., 3*np.minimum(fractions,1-fractions))[:,None]
        z0, z1 = self.update(start)[:,2], self.update(end)[:,2]
        upper = self.high - [.03,.04,.03]
        # Linearised outward motion of the lowest point at each end.
        def bottom(q):
            self.update(q)
            return np.array([self.bottom(ids) for ids in self.parts])
        ends = np.array([start,end])
        floor = np.array([bottom(q) for q in ends])
        # Bias the arch above the endpoint envelope, including the finger span.
        cruise = np.maximum(self.lift, floor.min(axis=0)+.055)
        lower[:,:,2] = np.maximum(lower[:,:,2], (1-ramp)*np.where(fractions[:,None]<.5,z0,z1) + ramp*cruise)
        grad = np.array([[(bottom(q+step)-v)/1e-5 for step in np.eye(14)*1e-5]
                         for q,v in zip(ends,floor)])
        def residual(x):
            if cancelled(): raise InterruptedError('Reset 规划已取消')
            knots = x.reshape(2,14)
            samples = []
            for q in base+weights@(knots-line):
                samples.append(self.update(q))
            tcp = np.stack(samples)
            slope = np.einsum('ij,ijk->ik',knots-ends,grad)
            lift = .04 - 4*(floor-floor.min(axis=0))
            return np.concatenate([np.minimum(tcp-lower,0).ravel(),np.minimum(upper-tcp,0).ravel(),
                                   np.minimum(slope-lift,0).ravel(), .015*(knots-line).ravel()])
        # Seed a delayed shoulder/elbow rotation on the side that dives.
        seed = line.copy()
        dive = self.update(line[0])[:,2] < np.minimum(z0,z1)
        for i in np.flatnonzero(dive):
            axes = 7*i + np.array([0,3])
            seed[0,axes] = start[axes]
        lo,hi = np.tile(lo,2),np.tile(hi,2)
        result = least_squares(residual,np.clip(seed.ravel(),lo,hi),bounds=(lo,hi),
                               max_nfev=45,ftol=1e-5)
        # Even on iteration limit only a full independent sample sweep can accept.
        return result.x.reshape(2,14)

"""Cold-restart an S4 checkpoint; from there, step new physics with a sensor policy."""
import os
for k,v in [('MUJOCO_GL','egl'),('PYOPENGL_PLATFORM','egl'),('EGL_PLATFORM','surfaceless'),
            ('LP_NUM_THREADS','1')]:
    os.environ.setdefault(k,v)
import argparse, json
from pathlib import Path
from unittest.mock import patch
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from PIL import Image
from rig import BASE, Cameras, build
from policy import servo, Halt
from observe import rz
import run
from scene_setup import draw_setup

class TestRig(run.Trial):
    def __init__(self,folder, seed, case):
        self.layout = draw_setup(seed)
        self.case = case
        self.rows = []
        self.shots = []
        self.samples = []
        self.side = dict(left='supply',right='assembly')
        with patch.object(run,'station',lambda layout:build(layout,case=='opaque')):
            super().__init__(folder)
        self.cam = Cameras(self.m,seed)

    def init_pose(self):
        # Only a single state from the previous run. No post-handoff actions.
        with np.load(BASE/'holdout'/'retry'/str(self.layout.seed)/'trace.npz') as z:
            ix = np.where(z['phase']==4)[0][-1]
            self.d.qpos[:] = z['qpos'][ix]
            self.restart_s = float(z['t'][ix])
        self.stage = 5
        self.name = 'settle'
        for s in self.side.values():
            self.d.ctrl[self.act[s]] = self.d.qpos[self.qidx[s]]
        self.set_grip(self.a,0)
        self.set_grip(self.b,255)
        mj.mj_forward(self.m,self.d)
        self.coupling()
        self.advance(.25)

    def coupling(self):
        # Internal physics only: passive screw and socket contact law.
        super().coupling()
        if self.case == 'free':
            for n in ('ring','tool'):
                self.d.xfrc_applied[self.bodyids[n],5] = 0.

    def tcp(self,s):
        # A distinct kinematics state is populated from the six encoders only.
        site = self.sites[s]
        self.k.qpos[self.qidx[s]] = self.d.qpos[self.qidx[s]]
        mj.mj_kinematics(self.m,self.k)
        return self.k.site_xpos[site].copy(),self.k.site_xmat[site].reshape(3,3).copy()

    def ik(self,s,p,r,seed,iters=50):
        # Same damped least-squares law as the old driver, restricted to one arm.
        q = seed.copy()
        k,idx,vid,site = self.k,self.qidx[s],self.vidx[s],self.sites[s]
        P,J = self._ljp,self._ljr
        for _ in range(iters):
            k.qpos[idx] = q
            mj.mj_kinematics(self.m,k)
            mj.mj_comPos(self.m,k)
            dp = p-k.site_xpos[site]
            dr = Rotation.from_matrix(r@k.site_xmat[site].reshape(3,3).T).as_rotvec()
            pe,re = np.linalg.norm(dp),np.linalg.norm(dr)
            if pe<.00014 and re<.0015:
                break
            mj.mj_jacSite(self.m,k,P,J,site)
            a = np.vstack([P[:,vid],.20*J[:,vid]])
            dq = a.T@np.linalg.solve(a@a.T+.00008*np.eye(6),np.r_[dp,.20*dr])
            q += dq*min(1,.21/(np.max(np.abs(dq))+1e-12))
            q[2] = np.clip(q[2],-3.13,3.13)
        return q,pe,re

    def sensors(self,key,name):
        rgb,dep = self.cam.capture(self.d,key)
        if self.case=='drop' and name=='aligned':
            if sum(k=='aligned' for k in self.shots)<2:
                rgb[:] = 72
                dep[:] = np.nan
        self.shots.append(name)
        if name in ('wheel','target','carried','hover','aligned','inserted','probe','turn_09','turn_18','turn_27') or name.startswith('turn_') and int(name[-2:])>=34:
            Image.fromarray(rgb).save(self.folder/(name+'.png'))
        return rgb,dep

    def pressure(self,side):
        # Scalar pad-normal load, independent of what touched each pad.
        channels = []
        for pads in self.pads[self.side[side]].values():
            total = 0.
            for ci,c in enumerate(self.d.contact):
                if any(idx in pads for idx in c.geom):
                    f = np.zeros(6)
                    mj.mj_contactForce(self.m,self.d,ci,f)
                    total += max(0.,f[0])
            channels.append(total)
        return channels

    def command(self,name,side,p,r,duration,settle):
        self.name = name
        if name.startswith('turn_'):
            self.stage = 6
        if name=='hover' and self.case in ('offset','drop'):
            # Single error in the commanded approach at a fixed nominal grasp
            # lever arm. Future motions are unaffected. No pose reads here.
            e = rz(np.deg2rad(8.))
            lever = np.array([.062,0.,0.])
            p = p+[.004,-.003,0.]+lever-e@lever
            r = e@r
        super().move(self.side[side],p,r,duration,settle)

    def log(self,name,**observation):
        self.rows.append(dict(name=name,sim_s=self.d.time,**observation))
        self.samples.append(self.d.qpos.copy())
        print(name,{k:round(float(v),3) if isinstance(v,(float,np.floating)) else v for k,v in observation.items()},flush=True)

    def execute(self):
        msg = ''
        try:
            servo(self.sensors,lambda s:self.tcp(self.side[s]),self.pressure,
                  lambda s,x:self.set_grip(self.side[s],x),self.command,self.advance,self.log)
        except (run.Stop,Halt) as exc:
            msg = str(exc)
        finally:
            self.cam.close()
        # Offline audit starts here; no return path to the controller.
        np.savez_compressed(self.folder/'states.npz', samples=self.samples,
                            qpos=self.frames, time=self.times, step=self.phases, label=self.names)
        from score import audit
        output = dict(seed=self.layout.seed,case=self.case,restart_s=self.restart_s,passed=not msg,stop=msg,
                      sim_s=self.d.time,frames=len(self.shots),observations=self.rows,
                      audit=audit(self.m,self.rows,self.samples))
        (self.folder/'result.json').write_text(json.dumps(output,ensure_ascii=False,indent=2))
        print('RESULT',self.layout.seed,self.case,output['passed'],msg,output['audit'],flush=True)

if __name__=='__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out',type=Path)
    ap.add_argument('--seed',type=int,default=30)
    ap.add_argument('--case',choices=['normal','offset','opaque','free','drop'],default='normal')
    args = ap.parse_args()
    TestRig(args.out,args.seed,args.case).execute()

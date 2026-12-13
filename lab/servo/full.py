"""Optional start-to-finish integration for the optical test fixture. No checkpoint input."""
from live import TestRig, run, Halt
import argparse, json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import mujoco as mj
from PIL import Image

from experiment import Pilot, plain
from observe import Blind, Frame
from vision import Unobserved
from planner import pair
from rig import Cameras
from view_sensor import sense
from flow import cycle
from score import audit

class Station(TestRig):
    # Reuse old routines limited to RGB-D, robot motion and pad pressure.
    sense_pads = Pilot.sense_pads
    take = Pilot.take
    track = Pilot.track
    brace = Pilot.brace
    mode = 'retry'

    def init_pose(self):
        home = {self.a:[.12765684,-1.27030062,-1.77202657,1.4715396,-1.5707829,1.69846383],
                self.b:[-3.07054048,-2.2339991,1.96312374,-1.29992209,-1.57079723,-1.49974386]}
        for s,q in home.items():
            self.d.qpos[self.qidx[s]] = q
            self.d.ctrl[self.act[s]] = q
            self.set_grip(s,0)
        mj.mj_forward(self.m,self.d)
        self.advance(.50)
        self.rng = np.random.default_rng(self.layout.seed+41400)
        self.checkpoints = []
        self.marks = []
        self.logbook = []

    def plan(self,observation):
        # Offline collision model. The source for pair() contains only the
        # robot encoders; the remaining joints are at model defaults.
        encoders = mj.MjData(self.m)
        for idx in self.qidx.values():
            encoders.qpos[idx] = self.d.qpos[idx]
        driver = SimpleNamespace(d=encoders,k=self.k,m=self.m,a=self.a,b=self.b,
                                 home=self.home,qidx=self.qidx,ik=self.ik)
        return pair(driver,observation)

    def note(self,event,**kw):
        self.logbook.append(dict(event=event,sim_s=self.d.time,**kw))

    def done(self,stage,**kw):
        self.marks.append(dict(step=stage,sim_s=self.d.time,**kw))
        self.checkpoints.append(self.d.qpos.copy())
        print('optical pass',stage,kw,flush=True)

    def command(self,name,*args):
        if name=='turn_01':
            self.done(5,probe_deg=self.rows[-1]['probe_deg'])
        super().command(name,*args)

    def initial_view(self):
        rgb,dep = sense(self.m,self.d)
        dep += self.rng.normal(0,.00013,dep.shape).astype('f')
        Image.fromarray(rgb).save(self.folder/'supply.png')
        return rgb,dep

    def view(self,key,name):
        cam = self.extra if key=='bay' else self.cam
        rgb,dep = cam.capture(self.d,key)
        Image.fromarray(rgb).save(self.folder/(name+'.png'))
        return Frame(key,self.tcp(self.b),rgb,dep)

    def execute(self):
        self.extra = Cameras(self.m,self.layout.seed+101,736)
        reason = ''
        try:
            cycle(self)
        except (Unobserved,Blind,Halt,run.Stop) as exc:
            reason = f'S{self.stage} {self.name}: {exc}'
        finally:
            self.cam.close()
            self.extra.close()
        np.savez_compressed(self.folder/'states.npz', qpos=self.frames,time=self.times,step=self.phases,
                            label=self.names,samples=self.samples,checkpoints=self.checkpoints)
        record = dict(seed=self.layout.seed,case=self.case,passed=not reason,stop=reason,
                      sim_s=self.d.time,steps=self.marks,observations=self.rows,notes=self.logbook,
                      audit=audit(self.m,self.rows,self.samples))
        if len(self.marks)==7:
            from score import final_audit
            record['independent'] = final_audit(self)
        (self.folder/'result.json').write_text(json.dumps(record,default=plain,indent=2))
        print('RESULT',self.layout.seed,self.case,len(self.marks),reason,flush=True)

if __name__=='__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out',type=Path)
    ap.add_argument('--seed',type=int,default=30)
    ap.add_argument('--case',choices=['normal','offset','drop'],default='normal')
    args = ap.parse_args()
    Station(args.out,args.seed,args.case).execute()

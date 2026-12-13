"""Independent feasibility bench, not a submission. Run from the experiment folder."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
os.environ.setdefault('OMP_NUM_THREADS','1')
from view_sensor import sense
import mujoco as mj
import argparse, math,json
from pathlib import Path
import numpy as np
from PIL import Image
from scene_setup import draw_setup
from vision import detect,Unobserved,track_disc,locate_hub
from station import TYRE_R,ROTOR_T,ENTRY,SEAT,HUB
from planner import pair
from run import Trial,Stop,top,rotz

def plain(x):
    if isinstance(x,np.ndarray): return x.tolist()
    if isinstance(x,np.generic): return x.item()
    raise TypeError(type(x).__name__)

class Pilot(Trial):
    def __init__(self,folder,seed,mode):
        self.layout=draw_setup(seed)
        self.mode=mode
        self.log=[]
        self.observed=None
        self.measure={}
        self.rng=np.random.default_rng(seed+41400)
        self.gated=False
        super().__init__(folder)

    def note(self,tag,**values):
        self.log.append(dict(t=round(self.d.time,4),stage=int(self.stage),event=tag,**values))
        print(tag,round(self.d.time,3),values,flush=True)

    def estimate(self):
        start=self.d.time
        for attempt in range(3):
            rgb,dep=sense(self.m,self.d)
            # 0.13 mm depth noise. A dropout corrupts only the image passed to the estimator.
            dep+=self.rng.normal(0,.00013,dep.shape).astype(np.float32)
            if self.d.time-start<self.layout.dropout_s:
                rgb[46:484,170:625,:]=[34,43,51]
                dep[46:484,170:625]=np.nan
            Image.fromarray(rgb).save(self.folder/f'camera-{attempt}.png')
            np.savez_compressed(self.folder/f'camera-{attempt}.npz',depth_tenth_mm=np.nan_to_num(dep*10000).round().astype('uint16'))
            try:
                obs=detect(rgb,dep)
            except Unobserved as exc:
                self.note('invalid_view',why=str(exc))
                if self.mode=='once':raise Stop('no reliable image')
                self.name='hold for a fresh image';self.advance(.46)
                continue
            self.note('valid_view',attempt=attempt,rotor=obs.rotor,ring=obs.ring,tool=obs.tool,yaw=obs.yaw,quality=obs.quality)
            self.observed=obs
            return obs
        raise Stop('observation retries exhausted')

    def sense_pads(self,arm):
        # Integrate pad loads, without looking up the object identity.
        right_left=[]
        for hand in self.pads[arm].values():
            total=0.
            for j,c in enumerate(self.d.contact):
                if any(i in hand for i in c.geom):
                    f=np.zeros(6);mj.mj_contactForce(self.m,self.d,j,f)
                    total+=max(0.,float(f[0]))
            right_left.append(total)
        return right_left

    def take(self,s,n,point,orient,opening,closing,approach=.100):
        self.name='approach '+n+' '+s
        self.set_grip(s,opening)
        self.move(s,point-approach*orient[:,2],orient)
        self.name='close '+n+' '+s
        self.move(s,point,orient,1.15,.22)
        for attempt in range(2):
            self.set_grip(s,closing)
            self.advance(.75 if n=='ring' else .60)
            forces=self.sense_pads(s)
            self.note('pad_measure',arm=s,part=n,forces=forces,attempt=attempt)
            if min(forces)>.04:return
            if self.mode=='once' or attempt or s!=self.b or n!='rotor': break
            self.check(min(self.sense_pads(self.a))>.04,'supply lost the plate')
            self.note('retain_and_retry',supply_forces=self.sense_pads(self.a))
            self.name='donor retains rotor while receiving fingers reopen'
            self.set_grip(s,opening);self.advance(.52)
            self.name='retry receiver closure'
        raise Stop('bilateral contact missing on '+s+' '+n)

    def set_grip(self,s,value):
        # Actuator-side fault model. A transient closing limit leaves a real gap between pads.
        if self.stage==1 and s==self.b and value==255 and not self.gated and self.layout.finger_limit_s>0:
            self.gated=True
            self.note('actuator_limit',duration=self.layout.finger_limit_s)
            self.limited_until=self.d.time+self.layout.finger_limit_s
        if hasattr(self,'limited_until') and s==self.b and self.d.time<self.limited_until:
            self.limit_demand=value
            value=min(100,value)
        super().set_grip(s,value)

    def advance(self,duration):
        # Restore the most recent command on the first timestep after the transient.
        if hasattr(self,'limited_until') and self.d.time+duration>=self.limited_until:
            first=round((self.limited_until-self.d.time)/self.m.opt.timestep)*self.m.opt.timestep
            if first>.0001:super().advance(first)
            del self.limited_until
            super().set_grip(self.b,self.limit_demand)
            duration-=first
        if duration>.0001:super().advance(duration)

    def track(self,hint,name,overhead=False):
        image,depth=sense(self.m,self.d,'overhead' if overhead else 'inspection')
        depth+=self.rng.normal(0,.00013,depth.shape).astype('f')
        Image.fromarray(image).save(self.folder/(name+'.png'))
        if name=='transfer':
            try:self.hub=locate_hub(depth)
            except Unobserved as exc:raise Stop('hub: '+str(exc))
            self.note('hub',position=self.hub)
        try: pos,rotation,area=track_disc(image,depth,hint,overhead)
        except Unobserved as exc:raise Stop('tracking '+name+': '+str(exc))
        tilt=float(np.rad2deg(np.arccos(np.clip(rotation[2,2],-1,1))))
        self.note(name,center=pos,normal=rotation[:,2],tilt_deg=tilt,pixels=area)
        return pos,rotation,tilt

    def step1(self):
        a,b=self.a,self.b
        self.stage_start(1,'acquire rotor')
        o=self.estimate()
        plan=pair(self,o)
        m,L,R,A,B=[plan[key] for key in ('handover','left','right','A','B')]
        self.note('pair',**plan)
        self.take(a,'rotor',o.rotor+L,A,120,255)
        p0,r0=self.tcp(a)
        obj,D,_=self.track(o.rotor,'lifting',True)
        self.name='level and carry rotor to shared workspace'
        self.move(a,m+D.T@(p0-obj),D.T@r0,2.65,.46)
        carried,C,tilt=self.track(m,'transfer')
        self.check(min(self.sense_pads(a))>.04,'supply lost grip')
        self.note('transfer_estimate',center=carried)
        self.check(tilt<3.,'transfer plane too steep')
        self.take(b,'rotor',carried+C@R,B,120,255)
        self.check(min(self.sense_pads(a))>.04,'supply released early')
        self.note('shared_grasp',supply=self.sense_pads(a),receiver=self.sense_pads(b))
        self.name='transfer rotor to assembly arm'
        self.set_grip(a,125);self.advance(.36);self.raise_hand(a);self.set_grip(a,0)
        self.name='verify isolated grip'
        # No object coordinates enter motion commands during the step. Both poses below are for scoring.
        actual0,_=self.pose('rotor')
        tip,ori=self.tcp(b);lift=np.array([.015,0,.018])
        self.move(b,tip+lift,ori,.85,.46)
        self.after,self.after_rot,tilt=self.track(carried+lift,'received')
        self.check(tilt<8.,'receiver alone cannot hold plate level')
        actual1,_=self.pose('rotor')
        hold=self.contact(b,'rotor')
        residual=np.linalg.norm((actual1-actual0)-lift)
        self.check(residual<.012 and min(hold.values())>.04 and max(self.contact(a,'rotor').values())<.02
                   and actual1[2]>.25,'failed independent handover audit')
        self.passed(1,receiver_pad_N=hold,rotor_height_m=float(actual1[2]),follow_error_mm=1000*residual,tilt_deg=tilt)

    def brace(self,s,sign):
        # The two arcs leave room for the handoff and tool sweep.
        self.name='brace tyre '+s
        theta=(2.66 if self.stage==5 else math.pi+.05) if sign<0 else -1.15
        p=self.hub+[TYRE_R*math.cos(theta),TYRE_R*math.sin(theta),.005]
        self.set_grip(s,0);self.above(s,p,theta,p[2]+.12)
        self.move(s,p,top(theta),1.45,.23);self.set_grip(s,235);self.advance(.50)
        self.check(min(self.sense_pads(s))>.025,'missing tyre contact')

    def step2(self):
        a,b=self.a,self.b
        self.stage_start(2,'seat rotor on hub')
        tip,ori=self.tcp(b)
        rel=self.after_rot.T@(tip-self.after)
        R=self.after_rot.T@ori
        self.brace(a,-1)
        self.name='approach observed axle'
        surface=self.hub+[0,0,.061]
        self.move(b,surface+rel+[0,0,.095],R,2.,.46)
        self.name='lower plate onto shoulder'
        self.move(b,surface+rel+[0,0,ROTOR_T/2+.0006],R,1.9,.46)
        self.set_grip(b,140);self.advance(.45)
        hp,hr=self.tcp(b);self.move(b,hp-hr[:,2]*.065,hr,.90,.3)
        self.open(b);self.raise_hand(b);self.advance(.4)
        # Stop/go audit of the physical outcome, no corrective action from true pose.
        p,D=self.pose('rotor')
        err=np.linalg.norm(p[:2]-HUB[:2])
        support=any({self.m.geom_bodyid[i] for i in c.geom}=={self.bodyids['rotor'],self.bodyids['wheel']}
                    and any(self.m.geom(i).name=='hub_shelf' for i in c.geom) for c in self.d.contact)
        self.check(err<.0042 and abs(p[2]-SEAT-ROTOR_T/2)<.002 and D[2,2]>.99 and support,'no rotor support on shoulder')
        self.passed(2,radial_offset_mm=1000*err,support=bool(support),height_mm=1000*p[2])

    def step3(self):
        a,b=self.a,self.b
        self.stage_start(3,'place lockring')
        self.brace(b,1);self.open(a);self.raise_hand(a)
        self.grip(a,'ring',[0,0,.002],0)
        self.name='carry loose ring to observed axle'
        pp,R=self.tcp(a)
        rel=pp-self.observed.ring
        goal=self.hub+[0,0,.061+ROTOR_T+.0032]
        self.move(a,pp+[0,0,.14],R,1.75,.46)
        self.move(a,goal+rel+[0,0,.065],R,1.70,.46)
        self.move(a,goal+rel+[0,0,.0003],R,1.35,.50)
        self.open(a);self.raise_hand(a);self.advance(.32)
        pos,_=self.pose('ring')
        err=np.linalg.norm(pos[:2]-HUB[:2])
        self.check(self.thread and err<.003 and abs(pos[2]-ENTRY)<.002,'ring missed the thread entrance')
        self.passed(3,radial_offset_mm=1000*err,entry_height_mm=1000*pos[2])

    def grip(self,s,n,offset,angle,approach=.10):
        if self.stage in (3,4) and s==self.a:
            phi=self.observed.yaw if n=='tool' else 0.
            point=getattr(self.observed,n)+rotz(phi)@offset
            return self.take(s,n,point,top(angle+phi),0,166 if n=='ring' else 255,approach)
        return super().grip(s,n,offset,angle,approach)

    def passed(self,n,**details):
        self.result.append({'step':n,'status':'passed','sim_s':round(self.d.time,3),**details})
        self.note('passed',**details)

    def save(self):
        self.finish()
        data=json.loads((self.folder/'result.json').read_text())
        if self.observed is not None:
            # Independent scoring against the recorded first frame. Never passed to detect or pair.
            initial=mj.MjData(self.m);initial.qpos[:]=self.frames[0];mj.mj_forward(self.m,initial)
            for part in ('rotor','ring','tool'):
                self.measure[part+'_xy_mm']=float(1000*np.linalg.norm(initial.body(part).xpos[:2]-getattr(self.observed,part)[:2]))
            if hasattr(self,'hub'):self.measure['hub_xy_mm']=1000*np.linalg.norm(self.hub[:2]-HUB[:2])
            self.measure['yaw_abs_deg']=abs(np.rad2deg(self.layout.tool_yaw-self.observed.yaw))
        data.update(setup=self.layout.record(),policy=self.mode,history=self.log,accuracy=self.measure,stop=self.stop_reason,
                    count=len(self.result),notes='Visual loose-part pickups and first exchange. Later assembly uses privileged simulator state. Passive screw approximation, two calibrated cameras with known dimensions.')
        (self.folder/'result.json').write_text(json.dumps(data,default=plain,indent=2,ensure_ascii=False))

def execute(path,seed,mode='retry',until=7):
    trial=Pilot(path,seed,mode)
    try:
        for n in range(1,until+1):getattr(trial,'step'+str(n))()
    except Stop as exc:
        trial.stop_reason=str(exc);trial.note('stop',reason=str(exc))
    finally:
        trial.save()

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('directory',type=Path)
    ap.add_argument('seed',type=int)
    ap.add_argument('--mode',choices=['once','retry'],default='retry')
    ap.add_argument('--until',type=int,default=7,choices=range(1,8))
    a=ap.parse_args()
    execute(a.directory,a.seed,a.mode,a.until)

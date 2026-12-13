"""Base physics, IK and late-stage model-assisted controller for experiment.py."""
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from station import (station, SIDE, JOINTS, HUB, SEAT, ROTOR_T, TYRE_R, ENTRY,
                     THREAD_LEAD, RING_H, HANDLE_Z, TOOL_START, DISC_START, RING_START)

def rotz(a):
    return Rotation.from_rotvec([0,0,a]).as_matrix()

def zangle(mat):
    return math.atan2(mat[1,0],mat[0,0])

def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))

def top(angle):
    y=np.array([math.cos(angle),math.sin(angle),0.])
    z=np.array([0.,0.,-1.])
    return np.column_stack((np.cross(y,z),y,z))

class Stop(Exception):
    pass

class Trial:
    def __init__(self, folder):
        self.folder=Path(folder)
        self.folder.mkdir(exist_ok=True,parents=True)
        self.m=station(getattr(self,'layout',None))
        self.thread_eq=self.m.equality('thread_engagement').id
        self.thread_phase_at_entry=None
        self.d=mj.MjData(self.m)
        self.k=mj.MjData(self.m)
        self.sites={s:self.m.site(s+'_grip_pinch').id for s in SIDE}
        self.qidx={s:np.array([self.m.jnt_qposadr[self.m.joint(s+'_'+j+'_joint').id] for j in JOINTS]) for s in SIDE}
        self.vidx={s:np.array([self.m.jnt_dofadr[self.m.joint(s+'_'+j+'_joint').id] for j in JOINTS]) for s in SIDE}
        self.act={s:np.array([self.m.actuator(s+'_'+j).id for j in JOINTS]) for s in SIDE}
        self.bodyids={n:self.m.body(n).id for n in ('rotor','wheel','ring','tool')}
        self.pads={s:{hand:{self.m.geom(s+'_grip_'+hand+'_pad'+str(i)).id for i in (1,2)}
                      for hand in ('left','right')} for s in SIDE}
        self.name='initial';self.stage=0; self.next_frame=0; self.frames=[]; self.times=[];self.phases=[]
        self.names=[];self.end_metrics=[];self.events=[];self.result=[]
        self.thread=False;self.socket=False;self.angle=0.;self.friction_anchor=0.;self.tool_angle=0.;self.slot_offset=0.
        self.t0=None;self.z0=None;self.last_yaw=None;self.tool_last=None;self.stop_reason=''
        self.a=SIDE[0];self.b=SIDE[1]
        self.qa={s:np.zeros(6) for s in SIDE}
        self.home={self.a:np.array([-.310,-.092,.355]),self.b:np.array([.308,.032,.350])}
        self.rest_rot={self.a:top(0),self.b:top(math.pi)}
        self.metrics={}
        self.force_record=[];self.paths=[]
        self.iteration=0
        self._ljp=np.zeros((3,self.m.nv));self._ljr=self._ljp.copy()
        self.init_pose()

    def pose(self,n):
        b=self.bodyids[n]
        return self.d.xpos[b].copy(),self.d.xmat[b].reshape(3,3).copy()

    def tcp(self,s):
        b=self.sites[s]
        return self.d.site_xpos[b].copy(),self.d.site_xmat[b].reshape(3,3).copy()

    def ik(self,s,p,r,seed,iters=50):
        q=seed.copy()
        P=self._ljp;J=self._ljr; k=self.k; idx=self.qidx[s];vid=self.vidx[s];site=self.sites[s]
        k.qpos[:]=self.d.qpos
        for _ in range(iters):
            k.qpos[idx]=q
            mj.mj_kinematics(self.m,k);mj.mj_comPos(self.m,k)
            dp=p-k.site_xpos[site]
            dr=Rotation.from_matrix(r@k.site_xmat[site].reshape(3,3).T).as_rotvec()
            pe=np.linalg.norm(dp);re=np.linalg.norm(dr)
            if pe<.00014 and re<.0015: break
            mj.mj_jacSite(self.m,k,P,J,site)
            a=np.vstack([P[:,vid],.20*J[:,vid]])
            e=np.r_[dp,.20*dr]
            dq=a.T@np.linalg.solve(a@a.T+.00008*np.eye(6),e)
            q+=dq*min(1,.21/(np.max(np.abs(dq))+1e-12))
            q[2]=np.clip(q[2],-3.13,3.13)
        return q,pe,re

    def init_pose(self):
        mj.mj_forward(self.m,self.d)
        for s in SIDE:
            best=None
            for pan in (0,-1.57,1.57,3.0,-3.0):
                for elbow in (1.75,-1.75):
                    seed=np.array([pan, -1.4 if elbow>0 else -.6, elbow,-1.7,-1.57,0.])
                    q,pe,re=self.ik(s,self.home[s],self.rest_rot[s],seed,100)
                    q=(q+np.pi)%(2*np.pi)-np.pi
                    # Prefer an up-bent shoulder with elbow and wrist clear of the work surface.
                    self.k.qpos[self.qidx[s]]=q;mj.mj_kinematics(self.m,self.k)
                    elbow_z=self.k.body(s+'_forearm_link').xpos[2]
                    score=pe*500+re*4+max(0,.33-elbow_z)*15+.025*np.linalg.norm(q)
                    if s==self.b:
                        mj.mj_forward(self.m,self.k)
                        for contact in self.k.contact:
                            match=[self.m.body(self.m.geom_bodyid[i]).name.startswith(s+'_') for i in contact.geom]
                            if sum(match)==1 and contact.dist<-.0005:
                                score+=4+20*abs(contact.dist)
                        score+=.25*(q[2]<0)
                    if best is None or score<best[0]:best=(score,q,pe)
            _,q,pe=best
            if pe>.003: raise RuntimeError((s,'home IK',pe))
            self.qa[s]=q.copy();self.d.qpos[self.qidx[s]]=q;self.d.ctrl[self.act[s]]=q
            self.set_grip(s,0)
        mj.mj_forward(self.m,self.d);self.advance(.50)

    def set_grip(self,s,value):
        self.d.ctrl[self.m.actuator(s+'_grip_fingers_actuator').id]=value

    def contact(self,s,n):
        out={h:0. for h in ('left','right')}
        bid=self.bodyids[n]
        for ci in range(self.d.ncon):
            c=self.d.contact[ci];i,j=c.geom
            if self.m.geom_bodyid[i]==bid: candidate=j
            elif self.m.geom_bodyid[j]==bid: candidate=i
            else: continue
            for side,ids in self.pads[s].items():
                if candidate in ids:
                    wrench=np.zeros(6);mj.mj_contactForce(self.m,self.d,ci,wrench)
                    out[side]+=max(0.,float(wrench[0]))
        return out

    def vels(self,n):
        v=np.zeros(6);mj.mj_objectVelocity(self.m,self.d,mj.mjtObj.mjOBJ_BODY,self.bodyids[n],v,0)
        return v

    def bearing_load(self):
        total=0.
        for ci,c in enumerate(self.d.contact):
            i,j=c.geom
            if {self.m.geom_bodyid[i],self.m.geom_bodyid[j]}!={self.bodyids['ring'],self.bodyids['rotor']}:
                continue
            if not any(self.m.geom(k).name.startswith('ring_bearing') for k in (i,j)):
                continue
            wrench=np.zeros(6)
            mj.mj_contactForce(self.m,self.d,ci,wrench)
            total+=max(0.,float(wrench[0]))
        return total

    def coupling(self):
        # Only the lead-in, the screw and the mating socket have an equivalent contact law.
        # The fingers, loose parts, tool handle, bench and wheel have ordinary dynamic contacts.
        d=self.d; m=self.m
        ring, R=self.pose('ring'); tilt=R[2,2];delta=ring[:2]-HUB[:2]
        r_id=self.bodyids['ring'];w_id=self.bodyids['wheel']; t_id=self.bodyids['tool']
        d.xfrc_applied[[r_id,w_id,t_id]]=0
        if not self.thread and np.linalg.norm(delta)<.0028 and tilt>.990 and ENTRY-.0015 < ring[2] < ENTRY+.0007:
            # Align the screw's angular reference to the thread start at entry.
            # Its travel and rotation remain passive and respond to the torque on the socket.
            guide=d.body('thread_guide').xmat.reshape(3,3)
            phase=wrap(zangle(R)-zangle(guide))
            self.thread_phase_at_entry=phase
            m.eq_data[self.thread_eq,6:10]=[math.cos(phase/2),0,0,math.sin(phase/2)]
            d.eq_active[self.thread_eq]=1
            self.thread=True
            self.last_yaw=wrap(float(d.joint('wheel_angle').qpos[0])-zangle(R))
            self.angle=0.;self.friction_anchor=0.
            self.events.append([round(d.time,3),'ring meets thread entry',*ring.tolist()])
        if not self.thread: return
        wt=float(d.joint('wheel_angle').qpos[0]);wv=float(d.joint('wheel_angle').qvel[0])
        yaw=wrap(wt-zangle(R)); self.angle+=wrap(yaw-self.last_yaw);self.last_yaw=yaw
        rv=self.vels('ring')
        # Reverse rotation past the unthreaded entry releases the passive guide.
        if self.angle<-.18:
            d.eq_active[self.thread_eq]=0
            self.thread=False;self.socket=False
            return
        tool,T=self.pose('tool')
        offset=np.linalg.norm(tool[:2]-ring[:2]);depth=ring[2]+RING_H-tool[2]
        phase=wrap(zangle(T)-zangle(R)); spacing=2*math.pi/12
        tooth=wrap(phase-round(phase/spacing)*spacing)
        if self.socket and (offset>.0053 or depth<.0003 or T[2,2]<.971):
            self.socket=False
        if not self.socket and offset<.0028 and depth>.0018 and depth<.011 and T[2,2]>.987 and abs(tooth)<.105:
            self.socket=True;self.slot_offset=phase
            self.events.append([round(d.time,3),'socket engaged',float(depth),float(offset)])
        if self.socket:
            tv=self.vels('tool')
            tau=float(np.clip(.40*wrap(phase-self.slot_offset)+.0016*(tv[2]-rv[2]),-.38,.38))
            d.xfrc_applied[r_id,5]+=tau;d.xfrc_applied[t_id,5]-=tau

    def advance(self,duration):
        n=max(1,round(duration/self.m.opt.timestep));d=self.d
        while n:
            near=self.thread or (self.stage>=3 and np.linalg.norm(d.xpos[self.bodyids['ring'],:2]-HUB[:2])<.018)
            jump=1 if near else min(6,n)
            if near: self.coupling()
            mj.mj_step(self.m,d,nstep=jump);n-=jump
            if d.time+1e-6>=self.next_frame:
                self.frames.append(d.qpos.copy());self.times.append(float(d.time))
                self.phases.append(self.stage);self.names.append(self.name)
                self.end_metrics.append([self.angle,float(d.xpos[self.bodyids['ring'],2]),float(d.joint('wheel_angle').qpos[0]),float(self.socket)])
                self.next_frame+=1/12

    def move(self,s,target,r=None,duration=1.6,settle=.43):
        target=np.asarray(target,dtype=float)
        start,rs=self.tcp(s)
        if r is None:r=rs
        self.paths.append(dict(step=self.stage,arm=s,motion=self.name,start_s=float(self.d.time),goal_m=target.tolist(),initial_m=start.tolist()))
        axis=Rotation.from_matrix(r@rs.T).as_rotvec()
        num=max(8,int(round(duration/.045)));q=self.d.qpos[self.qidx[s]].copy()
        for k in range(num):
            f=(k+1)/num;u=f*f*(3-2*f)
            p=start+u*(target-start);rot=Rotation.from_rotvec(axis*u).as_matrix()@rs
            q,pe,re=self.ik(s,p,rot,q,12)
            if pe>.020 or re>.16 or np.max(abs(q))>6.275:
                raise Stop(f'{self.name}: {s} IK error {pe:.4f}m {re:.3f}rad, q={q.round(2)}')
            self.d.ctrl[self.act[s]]=q;self.qa[s]=q
            self.advance(duration/num)
        self.paths[-1]['arrival_s']=float(self.d.time)
        self.advance(settle)
        self.paths[-1]['settled_s']=float(self.d.time)
        actual,_=self.tcp(s)
        if np.linalg.norm(actual-target)>.032:
            raise Stop(f'{self.name}: {s} TCP residual {np.linalg.norm(actual-target):.3f} m; target {target.round(3)} actual {actual.round(3)}')

    def above(self,s,p,angle,z):
        goal=np.array(p);goal[2]=z
        self.move(s,goal,top(angle))

    def grip(self,s,n,offset,angle,approach=.10):
        p,r=self.pose(n);target=p+r@np.asarray(offset)
        self.name='approach '+n+' '+s
        grasp_r=top(angle)
        if n=='tool' and s==self.b:
            grasp_r=Rotation.from_euler('y',38,degrees=True).as_matrix()@grasp_r
        self.set_grip(s,120 if n=='rotor' else 0)
        self.move(s,target-grasp_r[:,2]*approach,grasp_r)
        p,r=self.pose(n);target=p+r@np.asarray(offset)
        self.name='close '+n+' '+s
        self.move(s,target,grasp_r,1.15,.22);self.set_grip(s,166 if n=='ring' else 255)
        self.advance(.75 if n=='ring' else .6)
        contact=self.contact(s,n)
        if min(contact.values())<.04:
            raise Stop(f'{self.name}: incomplete bilateral pad contact {contact}; object {self.pose(n)[0].round(3)} tcp {self.tcp(s)[0].round(3)}')
        return contact

    def held(self,s,n,desired,rdes=None,duration=1.8,settle=.46):
        p,rot=self.pose(n);hand,hrot=self.tcp(s)
        if rdes is None:rdes=rot
        delta=rdes@rot.T
        self.move(s,np.asarray(desired)+delta@(hand-p),delta@hrot,duration,settle)

    def raise_hand(self,s,h=.095):
        p,r=self.tcp(s);self.move(s,p+[0,0,h],r,1.,.27)

    def open(self,s):
        self.set_grip(s,0);self.advance(.54)

    def reserve_wrist_travel(self,s):
        # The gripper is empty here. Rotate physically, before taking the tool, to reserve
        # a continuous full clockwise screw turn without exceeding the UR joint limits.
        start=self.d.qpos[self.qidx[s]].copy()
        if start[-1] < .7: return
        target=start.copy();target[-1]-=2*math.pi
        self.name='prepare empty wrist for full turn'
        for k in range(100):
            u=(k+1)/100; u=u*u*(3-2*u)
            self.d.ctrl[self.act[s]]=start+u*(target-start)
            self.advance(.055)
        self.advance(.68)
        self.check(abs(self.d.qpos[self.qidx[s][-1]]-target[-1])<.12,'empty wrist did not reach ready angle')
        self.qa[s]=target.copy()
        self.events.append([round(self.d.time,3),'empty wrist physically reoriented before receiving tool'])

    def stage_start(self,n,name):
        self.stage=n;self.name=name;print('START',n,name,round(self.d.time,2),flush=True)

    def check(self,condition,msg):
        if not condition:raise Stop(self.name+': '+msg)

    def step4(self):
        a,b=self.a,self.b
        self.stage_start(4,'handover socket handle')
        self.grip(a,'tool',[-.161,0,HANDLE_Z],math.pi/2)
        p,_=self.pose('tool');self.name='present handle'
        self.held(a,'tool',p+[0,0,.120],np.eye(3),1.5)
        self.held(a,'tool',[.160,-.145,.305],np.eye(3),1.8)
        self.open(b);self.raise_hand(b);self.reserve_wrist_travel(b)
        self.grip(b,'tool',[-.064,0,HANDLE_Z],-math.pi/2)
        self.open(a);self.raise_hand(a);self.name='check receiver tool grip'
        p,_=self.pose('tool');self.held(b,'tool',p+[0,0,.016],np.eye(3),.85)
        p1,_=self.pose('tool');c=self.contact(b,'tool')
        self.check(min(c.values())>.04 and np.linalg.norm(p1-(p+[0,0,.016]))<.014,'receiver did not retain handle')
        self.passed(4,receiver_pad_N=c)

    def step5(self):
        a,b=self.a,self.b
        self.stage_start(5,'insert socket')
        self.brace(a,-1)
        self.name='lower socket onto ring'
        ring,Rring=self.pose('ring'); initial_yaw=zangle(Rring)
        self.held(b,'tool',[*ring[:2],ring[2]+.065],rotz(initial_yaw),1.8)
        self.held(b,'tool',[*ring[:2],ring[2]+.0020],rotz(initial_yaw),1.6,.5)
        for phase in (.055,-.055,.10):
            if self.socket:break
            ring,_=self.pose('ring')
            self.held(b,'tool',[*ring[:2],ring[2]+.0018],rotz(initial_yaw+phase),.6)
        self.check(self.socket,'no geometric socket engagement '+str(self.pose('tool')[0]))
        self.name='test socket drive'
        before=self.angle;ring,_=self.pose('ring')
        self.held(b,'tool',[*ring[:2],ring[2]+.0020],rotz(initial_yaw-.115),.65)
        self.check(self.socket and self.angle-before>.035,'test twist did not transmit')
        self.passed(5,probe_ring_rotation_deg=round(math.degrees(self.angle-before),2),
                    socket_overlap_mm=round(1000*(self.pose('ring')[0][2]+RING_H-self.pose('tool')[0][2]),2))

    def step6(self):
        a,b=self.a,self.b
        self.stage_start(6,'brace tyre and tighten')
        self.t0=self.angle;self.z0=self.pose('ring')[0][2]
        wheel0=float(self.d.joint('wheel_angle').qpos[0])
        self.turn(b)
        turns=(self.angle-self.t0)/(2*math.pi);advance=(self.z0-self.pose('ring')[0][2])*1000
        brace=self.contact(a,'wheel');wheelturn=float(self.d.joint('wheel_angle').qpos[0])-wheel0
        self.check(turns>=.999 and abs(advance-THREAD_LEAD*1000*turns)<.45 and min(brace.values())>.04,
                   f'tightening criteria failed: turns={turns:.3f}, advance={advance:.3f} mm, brace={brace}')
        self.passed(6,ring_relative_turns=round(turns,4),axial_advance_mm=round(advance,3),
                    wheel_rotation_deg=round(math.degrees(wheelturn),2),tyre_pad_N=brace)

    def step7(self):
        a,b=self.a,self.b
        self.stage_start(7,'return tool and release both arms')
        r0=self.pose('ring')[0][2];p,R=self.pose('tool')
        self.name='release tyre for return handoff'
        # The tool stays supported at the socket while the supply gripper moves up to the handle.
        self.open(a)
        self.raise_hand(a,.129)
        p,R=self.pose('tool')
        self.grip(a,'tool',[-0.167,0,HANDLE_Z],zangle(R)+math.pi/2,.092)
        self.name='return handle to supply arm'
        both=[*self.contact(a,'tool').values(),*self.contact(b,'tool').values()]
        self.check(min(both)>.04,'return transfer needs both pairs of fingers')
        self.events.append([round(self.d.time,3),'tool held by both grippers for return',*both])
        self.open(b)
        hand,orient=self.tcp(b)
        self.move(b,hand-.088*orient[:,2],orient,1.0,.28)
        self.name='clear the handle return path'
        lifted,_=self.tcp(b)
        self.move(b,lifted+[.141,.011,.033],orient,1.28,.34)
        p,R=self.pose('tool')
        self.name='withdraw socket using supply arm'
        self.held(a,'tool',p+[0,0,.086],R,1.34)
        pads=self.contact(a,'tool')
        self.check(not self.socket and min(pads.values())>.04 and self.pose('tool')[0][2]>.223,'supply arm did not retain the tool')
        self.events.append([round(self.d.time,3),'supply arm holds returned tool alone',*pads.values()])
        self.name='return tool to rest'
        self.held(a,'tool',[.165,-.125,.249],np.eye(3),1.86)
        self.held(a,'tool',[*TOOL_START[:2],.133],np.eye(3),1.72)
        self.held(a,'tool',TOOL_START+[0,0,.0015],np.eye(3),1.7)
        self.open(a)
        self.raise_hand(a)
        self.advance(1.)
        t,T=self.pose('tool');ring,_=self.pose('ring');disc,_=self.pose('rotor')
        e=np.linalg.norm(t-TOOL_START)
        gaps={}
        for s in SIDE:
            l=self.d.geom(s+'_grip_left_pad1').xpos; r=self.d.geom(s+'_grip_right_pad1').xpos
            gaps[s]=round(float(np.linalg.norm(l-r)-.008)*1000,2)
        self.check(e<.022 and abs(ring[2]-r0)<.001 and np.linalg.norm(disc[:2]-HUB[:2])<.0042
                   and abs(disc[2]-SEAT-ROTOR_T/2)<.002 and self.pose('rotor')[1][2,2]>.99
                   and min(gaps.values())>70 and self.thread,'final settled state failed '+str((e,disc,ring,gaps)))
        load=self.bearing_load()
        self.check(load>.02,f'lockring bearing did not retain compressive contact, normal force {load:.5f} N')
        self.passed(7,tool_home_offset_mm=round(1000*e,2),ring_drift_mm=round(1000*abs(ring[2]-r0),3),open_gap_mm=gaps,rotor_seat_height_error_mm=round(1000*abs(disc[2]-SEAT-ROTOR_T/2),3), both_grippers_open=True, bearing_to_rotor_normal_N=round(load,4))

    def turn(self,s):
        # Drive the physical handle about the observed hub. The nominal trial uses one grip.
        angle=zangle(self.pose('tool')[1]);target_total=self.t0+2*math.pi+.105
        for index in range(44):
            if self.angle>=target_total: return
            self.name='turn handle with wheel braced'
            increment=min(.186,max(.054,target_total-self.angle+.014))
            angle-=increment
            ring,_=self.pose('ring')
            self.held(s,'tool',[*ring[:2],ring[2]+.0024],rotz(angle),.34,.06)
            self.check(self.socket,'socket disengaged during rotation at '+str(round((self.angle-self.t0)/(2*math.pi),3))+' relative turns')

    def finish(self):
        if self.times[-1] < self.d.time-1e-8:
            self.times.append(float(self.d.time));self.frames.append(self.d.qpos.copy())
            self.phases.append(self.stage);self.names.append(self.name)
            self.end_metrics.append([self.angle,float(self.pose('ring')[0][2]),float(self.d.joint('wheel_angle').qpos[0]),float(self.socket)])
        statuses={x['step']:x for x in self.result}
        if self.stop_reason and self.stage not in statuses:
            statuses[self.stage]={'step':self.stage,'status':'failed','why':self.stop_reason,'sim_s':round(self.d.time,3)}
        for i in range(1,8):
            statuses.setdefault(i,{'step':i,'status':'not_reached'})
        result={'steps':[statuses[i] for i in range(1,8)],'time_s':round(self.d.time,3),
                'events':self.events,'mujoco':mj.__version__, 'end_positions_m':{n:self.pose(n)[0].tolist() for n in self.bodyids},
                'notes':'Diagnostic replay of task order, using simulator poses, estimated dimensions, a passive helical joint and equivalent socket torque; all grasps use pad contact. No per-stage physics reset.'}
        (self.folder/'motion.json').write_text(json.dumps(self.paths,indent=2))
        (self.folder/'result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False))
        np.savez_compressed(self.folder/'trace.npz',qpos=self.frames,t=self.times,phase=self.phases,label=self.names,metrics=self.end_metrics)
        print('END',self.stage,self.stop_reason or 'completed',round(self.d.time,2),flush=True)


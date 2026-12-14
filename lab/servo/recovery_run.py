"""End-to-end tool drop/regrasp experiment, starting from loose parts."""
from full import Station
from types import SimpleNamespace
from pathlib import Path
import argparse
import json
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from policy import Halt
from observe import Blind
from recovery_vision import table_tool
from tool_recovery import GripLoss, recover
from drop_fault import ReleaseFault


class RecoveryStation(Station):
    def __init__(self, out, seed, enabled=True, fault=True, delay=None):
        self.fault = ReleaseFault(seed, fault, delay)
        self.recovery_enabled = enabled
        self.monitor = False
        self.low_for = 0.
        self.recovery_events = []
        self.view_count = 0
        self.recovery_result = None
        super().__init__(out, seed, 'normal')

    def advance(self, duration):
        # Small integration intervals let contact loss interrupt a motion rather
        # than discovering a drop after blindly finishing the whole trajectory.
        if self.fault.started is None and self.name != 'monitored tool transport' and not self.monitor:
            return super().advance(duration)
        remaining = round(duration/self.m.opt.timestep)
        while remaining > 0:
            steps = min(10, remaining)
            dt = steps*self.m.opt.timestep
            act = self.m.actuator(self.a+'_grip_fingers_actuator').id
            self.fault.update(self.d.time, self.name, self.d.ctrl, act)
            super().advance(dt)
            remaining -= steps
            if self.monitor:
                pads = self.sense_pads(self.a)
                self.low_for = self.low_for+dt if min(pads) < .025 else 0.
                if self.low_for >= .10:
                    self.monitor = False
                    # Stop at encoder pose, without changing any body position.
                    self.d.ctrl[self.act[self.a]] = self.d.qpos[self.qidx[self.a]]
                    self.event('PAD_LOSS', loads=pads)
                    raise GripLoss('sustained supply pad contact loss')

    def event(self, name, **values):
        row=dict(event=name,sim_s=float(self.d.time),**values)
        self.recovery_events.append(row)
        self.note(name,**values)
        self.name = 'recovery: '+name.lower()
        print('RECOVERY',row,flush=True)

    def look(self, label):
        self.view_count += 1
        frame=self.view('bay', f'recovery_{self.view_count:03d}_{label}')
        try:
            fitted=frame.socket()
            self.last_seen=fitted
            return fitted
        except Blind:
            # Explicit flipped-tool fallback based only on the same RGB-D.
            fitted = table_tool(frame, self.lift_expected_height if label=='after_lift' else .030, self.last_seen.r if label=='after_lift' else None)
            self.last_seen=fitted
            return fitted

    def retreat(self):
        self.monitor = False
        # Opening is safe only in this scoped empty/failed tool grasp; the other
        # arm stays held at its existing joint command.
        self.open(self.a)
        p,r=self.tcp(self.a)
        self.move(self.a,p+[0,0,.10],r,1.,.30)

    def feasible(self, point, orient):
        # Offline kinematics with only encoders. Never use a dropped object's
        # simulator pose in planning. Static fixtures + robot geometry screen
        # candidate vertical approaches and the connecting transit.
        k=mj.MjData(self.m)
        for indices in self.qidx.values():k.qpos[indices]=self.d.qpos[indices]
        start,rot=self.tcp(self.a)
        q=k.qpos[self.qidx[self.a]].copy()
        above=point+[0,0,.10]
        points=[(start+(above-start)*u,Rotation.from_rotvec(Rotation.from_matrix(orient@rot.T).as_rotvec()*u).as_matrix()@rot) for u in np.linspace(0,1,14)]
        points += [(above+(point-above)*u,orient) for u in np.linspace(0,1,12)]
        for p,r in points:
            q,pe,re=self.ik(self.a,p,r,q,45)
            if pe>.003 or re>.035 or np.max(abs(q))>6.26:
                print('PLAN_REJECT_IK', pe,re,flush=True)
                return False
            k.qpos[self.qidx[self.a]]=q
            mj.mj_forward(self.m,k)
            for c in k.contact:
                if c.dist >= -.0005:continue
                names=[self.m.body(self.m.geom_bodyid[g]).name for g in c.geom]
                a,b=names
                # Reject inter-arm contacts and supply robot with static bench
                # or wheel. Loose CAD objects at defaults are not observations.
                if any(n.startswith('supply_') for n in names):
                    other=b if a.startswith('supply_') else a
                    if other.startswith('assembly_') or other in ('world','wheel'):
                        print('PLAN_REJECT_CONTACT',names,[self.m.geom(g).name for g in c.geom],c.dist,point,p,flush=True)
                        return False
        return True

    def grasp(self,point,orient):
        self.name='recovery: regrasp handle'
        self.set_grip(self.a,0)
        self.move(self.a,point+[0,0,.10],orient,1.6,.25)
        self.move(self.a,point,orient,1.3,.25)
        self.set_grip(self.a,255)
        self.advance(.65)

    def lift(self,height):
        self.lift_expected_height=self.last_seen.p[2]+height
        self.name='recovery: test lift'
        p,r=self.tcp(self.a)
        self.move(self.a,p+[0,0,height],r,.9,.35)

    def upright(self,tool):
        lifted=tool.p+np.array([0.,0.,.10])
        if tool.r[2,2] >= 0:
            observed=self.look('upright_lift')
            self.name='recovery: present upright recovered tool'
            self.carry(observed,np.array([.13,-.22,.26]),2.)
            return np.array([.13,-.22,.26])
        self.name='recovery: move to flip clearance'
        p,r=self.tcp(self.a)
        offset=lifted-p
        # Fixed empty clearance zone, target tool pose still follows its observed
        # grasp transform. Roll around the gripper rather than the socket tip.
        center=np.array([-.08,-.34,.40])
        self.move(self.a,center,r,1.8,.3)
        # Normalize yaw while high above the table before rolling. This avoids
        # letting a random landing yaw choose a colliding forearm configuration.
        from observe import rz
        yaw_delta=np.pi/3-tool.theta
        Y=rz(yaw_delta)
        self.name='recovery: normalize held tool heading'
        self.move(self.a,center,Y@r,2.,.35)
        r=Y@r
        offset=Y@offset
        axis=Y@tool.r[:,0]
        candidates=[]
        for sign in (-1,1):
            q=self.d.qpos[self.qidx[self.a]].copy()
            good=True
            for angle in np.linspace(0,sign*np.pi,33)[1:]:
                D=Rotation.from_rotvec(angle*axis).as_matrix()
                q,pe,re=self.ik(self.a,center,D@r,q,70)
                if pe>.003 or re>.03 or np.max(abs(q))>6.1:
                    good=False;break
            if good:candidates.append(sign)
        if not candidates:raise Halt('UNRECOVERABLE: cannot turn tool upright safely')
        sign=candidates[0]
        self.name='recovery: turn recovered tool upright'
        for angle in np.linspace(0,sign*np.pi,25)[1:]:
            D=Rotation.from_rotvec(angle*axis).as_matrix()
            self.move(self.a,center,D@r,.40,.12)
        predicted=center+D@offset
        target=np.array([.21,-.30,.38])
        p,r=self.tcp(self.a)
        self.name='recovery: move into verification camera'
        self.move(self.a,p+target-predicted,r,2.,.35)
        return target

    def carry(self,tool,target,duration):
        p,r=self.tcp(self.a)
        D=tool.r.T
        self.move(self.a,target+D@(p-tool.p),D@r,duration,.46)

    def transport_tool(self,tool,target):
        # A table-bay transfer is a real transport leg, not a teleport or saved
        # state. It keeps a possible drop clear of the already installed rotor.
        checkpoint=tool.p+np.array([-.035,.052,.015])
        self.name='monitored tool transport'
        self.monitor=True
        self.low_for=0.
        try:
            self.carry(tool,checkpoint,1.8)
            measured=self.look('transport_check')
            if np.linalg.norm(measured.p-checkpoint)>.025:
                raise GripLoss('visual tool following residual')
        except GripLoss:
            self.monitor=False
            io=SimpleNamespace(event=self.event,retreat=self.retreat,look=self.look,
                               wait=self.advance,feasible=self.feasible,grasp=self.grasp,
                               pads=lambda:self.sense_pads(self.a),lift=self.lift,upright=self.upright)
            self.recovery_result=recover(io,tool,self.recovery_enabled)
        finally:
            self.monitor=False
        current=self.look('resume')
        self.name='resume tool handover'
        if self.recovery_result is None:
            self.carry(current,target,2.)
        if self.recovery_result is not None:
            # Level the held tool using optical pose before receiver contact.
            current=self.look('level_before_handoff')
            p,r=self.tcp(self.a)
            from observe import rz
            D=rz(current.theta)@current.r.T
            self.move(self.a,current.p+D@(p-current.p),D@r,1.1,.4)
        self.event('RESUMED_HANDOVER')

    def withdraw_donor(self):
        p,r=self.tcp(self.a)
        self.name='recovery: withdraw inverted donor'
        tool=self.view('wrist','donor_withdraw_target').socket()
        self.move(self.a,p-.085*tool.r[:,0],r,1.,.35)

    def restore_empty_supply(self):
        self.name='recovery: park empty supply arm'
        p,r=self.tcp(self.a)
        self.move(self.a,np.array([-.14,-.34,.43]),r,1.8,.35)
        start=self.d.qpos[self.qidx[self.a]].copy()
        target=np.array([.12765684,-1.27030062,-1.77202657,1.4715396,-1.5707829,1.69846383])
        self.name='recovery: return empty arm to ready posture'
        for u in np.linspace(0,1,400)[1:]:
            f=u*u*(3-2*u)
            self.d.ctrl[self.act[self.a]]=start+f*(target-start)
            self.advance(.04)
        self.advance(1.)
        if np.max(abs(self.d.qpos[self.qidx[self.a]]-target))>.1:
            raise Halt('UNRECOVERABLE: empty arm ready posture failed')
        self.event('READY_TO_BRACE')

    def level_receiver(self):
        # Recovered grasp can sag after donor release. Estimate its full plane
        # (same residual/marker gates), actively level it, then apply the normal
        # stricter upright acceptance before resuming assembly.
        tool=self.view('wrist','received_tilt').socket(min_up=.80)
        p,r=self.tcp(self.b)
        from observe import rz
        D=rz(tool.theta)@tool.r.T
        self.name='recovery: level receiving tool'
        self.move(self.b,tool.p+D@(p-tool.p),D@r,1.6,.5)
        self.view('wrist','received_leveled').socket()

    def execute(self):
        try:
            super().execute()
        finally:
            p=self.folder/'result.json'
            if p.exists():
                r=json.loads(p.read_text())
                outcome=vars(self.recovery_result) if self.recovery_result else None
                if outcome is None and any(e['event']=='SUSPECTED_LOSS' for e in self.recovery_events):
                    outcome=dict(status='UNRECOVERABLE',holder=None,position=None,
                        attempts=sum(e['event']=='REGRASP_PLANNING' for e in self.recovery_events),reason=r['stop'])
                r['recovery']=dict(enabled=self.recovery_enabled,events=self.recovery_events,outcome=outcome)
                r['fault']=dict(enabled=self.fault.enabled,delay=self.fault.delay,events=self.fault.events)
                p.write_text(json.dumps(r,indent=2))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out',type=Path)
    ap.add_argument('--seed',type=int,default=30)
    ap.add_argument('--no-recovery',action='store_true')
    ap.add_argument('--no-fault',action='store_true')
    ap.add_argument('--delay',type=float)
    a=ap.parse_args()
    if a.out.exists():raise SystemExit('Choose a new output directory')
    trial=RecoveryStation(a.out,a.seed,not a.no_recovery,not a.no_fault,a.delay)
    trial.execute()
    r=json.loads((a.out/'result.json').read_text())
    if not (r['passed'] and r.get('independent',{}).get('settled')):raise SystemExit(1)

"""Paired grasp search. Angles are in radians, geometry in metres."""
import numpy as np
from scipy.spatial.transform import Rotation
from run import top,rotz,Stop
import mujoco as mj

def pair(robot,observation):
    a,b=robot.a,robot.b
    c=observation.rotor
    radius=.5*(observation.inner+observation.radius)
    if observation.radius-observation.inner<.014:
        raise Stop('too little solid metal for a 14 mm pad')
    # The rendezvous is between the supply area and the two homes. Search the common workspace.
    home=(robot.home[a]+robot.home[b])/2
    midpoint=home*.82+c*.18
    midpoint[1]=(home[1]+c[1])*.5-.023
    midpoint[2]=.305
    feasible=[]
    for phi in (0., -.065,.065):
        u=np.array([np.cos(phi),np.sin(phi),0.])
        left=-radius*u+[0,0,.007]
        right=(radius+.0009)*u+[0,0,.007]
        A=top(phi)
        B=rotz(phi)@Rotation.from_euler('y',30,degrees=True).as_matrix()@top(0)
        for y in (0.,.015,-.015):
            m=midpoint+[0,y,0]
            qp={}
            cost=1.6*abs(phi)+3*abs(y)
            for arm,p,R in ((a,c+left,A),(a,m+left,A),(b,m+right,B)):
                seed=qp.get(arm,robot.d.qpos[robot.qidx[arm]])
                q,pe,re=robot.ik(arm,p,R,seed,55)
                if pe>.001 or re>.01 or np.max(abs(q))>6.26:
                    break
                cost+=np.linalg.norm(q-seed)*.09
                qp[arm]=q
            else:
                # Screen both open hands together. This check covers the rendezvous, not the full swept volume.
                k=robot.k
                k.qpos[:]=robot.d.qpos
                for hand,q in qp.items():
                    k.qpos[robot.qidx[hand]]=q
                mj.mj_forward(robot.m,k)
                if any({robot.m.body(robot.m.geom_bodyid[i]).name.split('_')[0] for i in ct.geom}=={a,b}
                       for ct in k.contact):
                    continue
                feasible.append((cost,m,left,right,A,B,phi))
    if not feasible:
        raise Stop("no reachable handover")
    cost,m,left,right,A,B,phi=min(feasible,key=lambda x:x[0])
    return dict(handover=m,left=left,right=right,A=A,B=B,phi=phi,feasible=len(feasible),cost=cost)

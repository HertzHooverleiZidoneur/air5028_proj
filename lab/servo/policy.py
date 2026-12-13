"""Sampled pose-based visual servo. Input boundary: RGB-D, joint FK, two pad pairs.
The only outputs to the plant are wrist motions, gripper commands and a hold.
"""
from dataclasses import dataclass
import numpy as np
from observe import Frame, Part, Blind, wrap, rz

class Halt(Exception):
    pass

@dataclass
class Measurement:
    tool: Part
    ring: Part
    hub: Part

    @property
    def offset(self):
        return np.linalg.norm((self.tool.p-self.ring.p)[:2])

    @property
    def phase(self):
        return wrap((self.tool.theta-self.ring.theta)*12)/12

    @property
    def overlap(self):
        return self.ring.p[2]+.008-self.tool.p[2]

    @property
    def relative(self):
        return wrap(self.hub.theta-self.ring.theta)

    @property
    def drop(self):
        return self.hub.p[2]-self.ring.p[2]

def require(ok, msg):
    if not ok:
        raise Halt(msg)

def check_drive(v):
    require(v.offset<.0035 and .002 < v.overlap < .010, 'socket outside visual seating range')

def servo(image, fk, pads, grip, move, wait, log):
    # Camera frames are contemporaneous with the robot encoders.
    def read(name, mode='both'):
        key = 'closeup' if mode=='target' else 'wrist'
        for i in range(3):
            rgb,depth = image(key, name)
            view = Frame(key, fk('right'), rgb, depth)
            try:
                if mode=='target':
                    return view.pair('ring'), view.pair('hub')
                tool = view.socket()
                if mode=='tool':
                    return tool
                return Measurement(tool, view.pair('ring'), view.pair('hub'))
            except Blind as exc:
                log(name, missing=str(exc), attempt=i+1)
                if i==2:
                    raise Halt('missing visual evidence at '+name) from exc
                wait(.18)

    def report(name, v, **extra):
        log(name, offset_mm=1000*v.offset, tooth_deg=np.degrees(v.phase),
            overlap_mm=1000*v.overlap, ring_deg=np.degrees(v.ring.theta),
            hub_deg=np.degrees(v.hub.theta), tool_deg=np.degrees(v.tool.theta),
            rel_deg=np.degrees(v.relative), drop_mm=1000*v.drop,
            **extra)

    def steer(v, name, gap, angle, duration, settle):
        require(min(pads('right'))>.04, 'tool hand lost contact')
        require(min(pads('left'))>.025, 'brace lost contact')
        p,r = fk('right')
        D = rz(angle)@v.tool.r.T
        goal = v.ring.p + [0,0,gap]
        move(name,'right',goal+D@(p-v.tool.p),D@r,duration,settle)
        return read(name)

    # S5: localise the wheel before the hand covers it. The grasped tool is
    # observed separately. This target is used only for the gross approach.
    _,hub = read('wheel','target')
    a = 2.66
    xy = .275*np.array([np.cos(a),np.sin(a),0.])
    point = hub.p+xy+[0.,0.,.005]
    y = np.array([np.cos(a),np.sin(a),0.])
    z = np.array([0.,0.,-1.])
    orient = np.column_stack([np.cross(y,z),y,z])
    grip('left',0.)
    move('brace_approach','left',point+[0,0,.12],orient,1.60,.43)
    move('brace','left',point,orient,1.45,.23)
    grip('left',235.)
    wait(.50)
    ring,hub = read('target','target')
    v = Measurement(read('carried','tool'),ring,hub)
    v = steer(v,'hover',.065,v.tool.theta-v.phase,1.8,.46)
    report('hover',v)
    require(v.offset<.018,'excessive approach error')
    v = steer(v,'aligned',.015,v.tool.theta-v.phase,1.15,.36)
    report('aligned',v)
    require(v.offset<.0018 and abs(v.phase)<np.deg2rad(3.),'cannot align above ring')
    v = steer(v,'inserted',.002,v.tool.theta-v.phase,.72,.40)
    report('inserted',v)
    check_drive(v)
    before = v
    v = steer(v,'probe',.002,v.tool.theta-.115,.65,.46)
    probe = wrap(v.relative-before.relative)
    tool_step = wrap(before.tool.theta-v.tool.theta)
    report('probe',v,probe_deg=np.degrees(probe),tool_step_deg=np.degrees(tool_step))
    check_drive(v)
    require(.035<probe<.19 and .45*tool_step<probe<1.45*tool_step and tool_step>.055,
            'no matching ring motion on probe')
    # S6: unwrap *relative* motion across frames. Tool rotation alone cannot
    # reach the completion threshold. The probe is excluded from the turn.
    start = v
    progress = 0.
    # Independently require a full turn plus a 3° measurement margin. Keep
    # the nominal 6° motion horizon for speed planning only; demanding it at
    # the end could drive the handle on a ring that has already seated.
    required = 2*np.pi+np.deg2rad(3.)
    target = 2*np.pi+.105
    angle = v.tool.theta
    for i in range(44):
        if progress>=required:
            break
        name = f'turn_{i+1:02d}'
        angle -= np.clip(target-progress+.014,.054,.186)
        old = v
        v = steer(old,name,.0024,angle,.34,.06)
        step = wrap(v.relative-old.relative)
        progress += step
        advance = 1000*(v.drop-start.drop)
        report(name,v,turns=progress/(2*np.pi),advance_mm=advance,step_deg=np.degrees(step))
        check_drive(v)
        require(-.08<step<.42,'implausible ring motion')
        require(abs(wrap(v.hub.theta-start.hub.theta)) < .15,'wheel slipping')
        if i%3==0:
            checkpoint = progress-step
        # Once the angle is reached the final pitch check takes priority.
        # A slow last stroke on a seated ring is not by itself a stall.
        if i%3==2 and progress<required:
            require(progress-checkpoint>.09,'ring is not following')
    require(progress>=required,'turn limit')
    require(abs(advance-1.25*progress/(2*np.pi))<.45,'inconsistent axial advance')
    require(min(pads('left'))>.04 and min(pads('right'))>.04,'lost grip')

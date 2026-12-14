"""Optical motions outside of S5/S6. Uses only the robot adapter, RGB-D and fitted poses."""
import numpy as np
from observe import rz, wrap
from policy import servo, require, Halt
from optics_config import WRIST_R
from vision import Reading, backproject, choose, circle, track_disc, Unobserved
from scene_setup import ORIGIN

X,Y = np.eye(3)[:2]
Z = np.array([0.,0.,1.])

def down(a):
    y = np.cos(a)*X+np.sin(a)*Y
    return np.column_stack((np.cross(y,-Z),y,-Z))

def initial_parts(rgb,dep,tool):
    # Nominal tray heights and radii from CAD, unknown XY.
    height = ORIGIN[2]-dep
    def measure(z,r,n,h,name):
        v,u = choose((abs(height-z)<.0011)&(np.ptp(rgb,axis=2)<51),n)
        top = float(np.median(height[v,u]))
        xy = backproject(v,u,top)
        c,radius,_ = circle(xy,r,name)
        return np.r_[c,top-h],radius,xy
    rotor,r,metal = measure(.044,.078,21500,.0015,'rotor')
    ring,_,_ = measure(.032,.023,1600,.008,'ring')
    bins = np.linspace(.045,.073,57)
    counts = np.histogram(np.linalg.norm(metal-rotor[:2],axis=1),bins)[0]
    coverage = counts*((ORIGIN[2]-rotor[2]-.0015)/(dep.shape[0]/2/np.tan(np.deg2rad(17.5))))**2
    band = bins[np.argmax(coverage/(np.pi*np.diff(bins**2))>.65)]
    require(.055<band<.063,'unknown solid lip')
    return Reading(rotor,ring,tool.p,tool.theta,r,float(band),{})

def plate_on_hub(im):
    # Track the outer metal edge in the wider hub view; ignore the bright
    # raised fingers, centre shaft and table using the depth plane.
    hub = im.pair('hub')
    z = im.eye[2]-im.depth
    v,u = np.nonzero(abs(z-(hub.p[2]+.064))<.0008)
    if len(u)<2000:
        raise Halt('cannot see rotor shoulder')
    uv = np.column_stack([u+.5-im.w/2,im.h/2-.5-v])
    xy = im.eye[:2]+uv*(im.depth[v,u,None]/im.f)
    radial = np.linalg.norm(xy-hub.p[:2],axis=1)
    mask = (radial>.060)&(radial<.087)
    center,r,res = circle(xy[mask],.078,'seated rotor')
    return np.r_[center,np.median(z[v[mask],u[mask]])-.0015],hub

def check_ring(im):
    ring,hub = im.pair('ring'),im.pair('hub')
    err = np.linalg.norm((ring.p-hub.p)[:2])
    require(err<.003 and abs(ring.p[2]-hub.p[2]-.0672)<.002,'ring not near entry')
    return ring,hub

def cycle(robot):
    a,b = robot.a,robot.b
    def held(s,tool,xyz,r,dt=1.8,settle=.46):
        require(min(robot.sense_pads(s))>.04,'handle contact lost')
        p,ori = robot.tcp(s)
        D = r@tool.r.T
        robot.move(s,xyz+D@(p-tool.p),D@ori,dt,settle)

    robot.stage_start(1,'pickup')
    o = initial_parts(*robot.initial_view(),robot.view('bay','tool_start').socket())
    plan = robot.plan(o)
    m,L,R,A,B = [plan[k] for k in ('handover','left','right','A','B')]
    robot.take(a,'rotor',o.rotor+L,A,120,255)
    p,ori = robot.tcp(a)
    obj,D,_ = robot.track(o.rotor,'lifting',True)
    robot.name = 'carry rotor'
    robot.move(a,m+D.T@(p-obj),D.T@ori,2.65,.46)
    carried,C,tilt = robot.track(m,'transfer')
    require(tilt<3. and min(robot.sense_pads(a))>.04,'lost level grasp')
    robot.take(b,'rotor',carried+C@R,B,120,255)
    require(min(robot.sense_pads(a))>.04,'lost supply grasp before handoff')
    robot.name = 'transfer rotor'
    robot.set_grip(a,125)
    robot.advance(.36)
    robot.raise_hand(a)
    robot.set_grip(a,0)
    before,_,_ = robot.track(carried,'before_lift')
    p,ori = robot.tcp(b)
    lift = np.array([.015,0.,.018])
    robot.move(b,p+lift,ori,.85,.46)
    after,rot,tilt = robot.track(before+lift,'received')
    residual = np.linalg.norm(after-before-lift)
    require(min(robot.sense_pads(b))>.04 and max(robot.sense_pads(a))<.02 and
            residual<.012 and after[2]>.25 and tilt<8.,'receiver did not lift disc')
    robot.done(1,lift_error_mm=1000*residual,tilt_deg=tilt)

    robot.stage_start(2,'place plate')
    tip,ori = robot.tcp(b)
    rel = rot.T@(tip-after)
    r = rot.T@ori
    robot.brace(a,-1)
    surface = robot.hub+.061*Z
    robot.move(b,surface+rel+.095*Z,r,2.,.46)
    robot.move(b,surface+rel+.0021*Z,r,1.9,.46)
    robot.set_grip(b,140)
    robot.advance(.45)
    p,r = robot.tcp(b)
    robot.move(b,p-.065*r[:,2],r,.9,.3)
    robot.open(b)
    robot.raise_hand(b)
    robot.advance(.4)
    disc,hub = plate_on_hub(robot.view('wide','seated'))
    robot.hub = hub.p
    err = np.linalg.norm((disc-hub.p)[:2])
    require(err<.0042 and abs(disc[2]-hub.p[2]-.0625)<.002,'disc off centre')
    robot.done(2,offset_mm=1000*err)

    robot.stage_start(3,'place lockring')
    robot.brace(b,1)
    robot.open(a)
    robot.raise_hand(a)
    robot.take(a,'ring',o.ring+.002*Z,down(0.),0,166)
    p,r = robot.tcp(a)
    rel = p-o.ring
    target = robot.hub+.0672*Z
    robot.move(a,p+.14*Z,r,1.75,.46)
    robot.move(a,target+rel+.065*Z,r,1.7,.46)
    robot.move(a,target+rel+.0003*Z,r,1.35,.5)
    robot.open(a)
    robot.raise_hand(a)
    robot.advance(.32)
    # Withdraw from the optical axis before verifying the lockring.
    p,r = robot.tcp(a)
    robot.move(a,p-.255*X-.030*Y,r,1.7,.28)
    ring,hub = check_ring(robot.view('closeup','lockring'))
    robot.done(3,offset_mm=1000*np.linalg.norm((ring.p-hub.p)[:2]))

    robot.stage_start(4,'clear receiver')
    robot.open(b)
    robot.raise_hand(b)
    p,r = robot.tcp(b)
    robot.move(b,p+[.100,.050,.018],r,1.30,.35)
    robot.reserve_wrist_travel(b)
    tool = robot.view('bay','pickup').socket()
    robot.take(a,'tool',tool.p+tool.r@[-.161,0.,.022],down(tool.theta+np.pi/2),0,255)
    robot.name = 'present handle'
    tool = robot.view('bay','handle').socket()
    held(a,tool,tool.p+.120*Z,np.eye(3),1.5)
    tool = robot.view('bay','raised').socket()
    if hasattr(robot, 'transport_tool'):
        robot.transport_tool(tool, np.array([.160,-.145,.305]))
    else:
        held(a,tool,np.array([.160,-.145,.305]),np.eye(3))
    tool = robot.view('bay','present').socket()
    robot.take(b,'tool',tool.p+tool.r@[-.064,0.,.022],
               (tool.r@WRIST_R if getattr(robot,'recovery_result',None) else WRIST_R),0,255)
    require(min(robot.sense_pads(a))>.04,'supply released too soon')
    robot.open(a)
    if getattr(robot,'recovery_result',None):
        robot.withdraw_donor()
        robot.level_receiver()
    else:
        robot.raise_hand(a)
    before = robot.view('wrist','received_tool').socket()
    held(b,before,before.p+.016*Z,np.eye(3),.85)
    after = robot.view('wrist','raised_tool').socket()
    err = np.linalg.norm(after.p-before.p-.016*Z)
    require(min(robot.sense_pads(b))>.04 and err<.014,'lost tool in handoff')
    robot.done(4,lift_error_mm=1000*err)
    if getattr(robot,'recovery_result',None):
        robot.restore_empty_supply()

    robot.stage_start(5,'visual alignment')
    servo(robot.sensors,lambda s:robot.tcp(robot.side[s]),robot.pressure,
          lambda s,x:robot.set_grip(robot.side[s],x),robot.command,robot.advance,robot.log)
    robot.done(6,turns=robot.rows[-1]['turns'],advance_mm=robot.rows[-1]['advance_mm'])

    robot.stage_start(7,'give handle back')
    robot.open(a)
    robot.raise_hand(a,.129)
    im = robot.view('wrist','return_handoff')
    z0 = im.pair('ring').p[2]
    tool = im.socket()
    robot.take(a,'tool',tool.p+tool.r@[-.167,0.,.022],down(tool.theta+np.pi/2),0,255,.092)
    require(min(robot.sense_pads(b))>.04,'lost receiver during return')
    robot.open(b)
    p,r = robot.tcp(b)
    robot.move(b,p-.088*r[:,2],r,1.,.28)
    p,r = robot.tcp(b)
    robot.move(b,p+[.244,.060,.049],r,1.85,.34)
    robot.name = 'withdraw tool'
    im = robot.view('closeup','extract')
    tool,hub = im.socket(),im.pair('hub')
    original = tool.p[2]
    for i,(dz,dt,pause) in enumerate([(.003,.54,.25),(.018,.60,.22),(.086,1.1,.46)]):
        held(a,tool,np.r_[hub.p[:2],original+dz],rz(tool.theta),dt,pause)
        tool = robot.view('closeup',f'extract_{i}').socket()
    require(tool.p[2]-z0>.050,'failed to lift socket')
    robot.name = 'rest tool'
    rack = np.array([.206,-.340,.025])  # calibrated fixed return fixture
    held(a,tool,np.array([.165,-.125,.249]),np.eye(3),1.86)
    held(a,robot.view('bay','away').socket(),rack+.108*Z,np.eye(3),1.72)
    held(a,robot.view('bay','above_rack').socket(),rack+.0015*Z,np.eye(3),1.7)
    robot.open(a)
    robot.raise_hand(a)
    robot.advance(1.)
    home = robot.view('bay','rested').socket()
    im = robot.view('wide','final')
    disc,hub = plate_on_hub(im)
    ring = im.pair('ring')
    err = np.linalg.norm(home.p-rack)
    require(err<.022 and abs(ring.p[2]-z0)<.001 and np.linalg.norm((disc-hub.p)[:2])<.0042
            and max(robot.sense_pads(a)+robot.sense_pads(b))<.02,'final optical check failed')
    robot.done(7,return_mm=1000*err,drift_mm=1000*abs(ring.p[2]-z0))

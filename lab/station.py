"""Reference-video diagnostic station. All lengths are provisional and in metres."""
from pathlib import Path
import os
from scene_setup import ORIGIN, SIDE_EYE, RIGHT, UP, FOV_Y, W, H
import math
from xml.etree.ElementTree import Element, SubElement, tostring

import mujoco as mj
import numpy as np

ROOT=Path(__file__).resolve().parent
LAB=Path(os.getenv("BIKE_ASSETS",str(ROOT/"assets")))
if 'BIKE_ASSETS' not in os.environ and not LAB.is_dir():
    LAB=next((p/'air5058-lab1-racing/air5058-lab2-findingCube/student/assets' for p in ROOT.parents
              if (p/'air5058-lab1-racing/air5058-lab2-findingCube/student/assets').is_dir()),LAB)
HUB = np.array([.120, .085, .107])
TYRE_R = .275
SEAT = HUB[2] + .061
ROTOR_R = .078
ROTOR_T = .003
RING_R = .023
RING_H = .008
BEARING_DROP = 0.00198
THREAD_LEAD = .00125
ENTRY = SEAT + ROTOR_T + .0032
DISC_START = np.array([-.270,-.193,.041 + ROTOR_T/2])
RING_START = np.array([-.090,-.266,.024])
TOOL_START = np.array([.206,-.340,.025])
HANDLE_Z = .022
SIDE = ('supply','assembly')
JOINTS = ('shoulder_pan','shoulder_lift','elbow','wrist_1','wrist_2','wrist_3')

def fmt(value):
    if isinstance(value,(tuple,list,np.ndarray)):
        return ' '.join(format(float(x),'.8g') for x in value)
    return str(value)

def el(parent,tag,**attrs):
    return SubElement(parent,tag,{key:fmt(val) for key,val in attrs.items()})

def geom(b,name,shape,mat,**kw):
    return el(b,'geom',name=name,type=shape,material=mat,**kw)

def visual(b,name,shape,mat,**kw):
    return geom(b,name,shape,mat,contype=0,conaffinity=0,**kw)

def xy(r,a):
    return np.array([r*math.cos(a), r*math.sin(a)])

def band(body,prefix,inside,outside,bottom,top,material,segments=32,contact=True):
    for i in range(segments):
        angle=2*math.pi*(i+.5)/segments
        inner = .0182 if prefix=='disc_bore' and i%4 in (0,1) else inside
        mid=(inner+outside)/2
        p=xy(mid*math.cos(math.pi/segments),angle)
        half_len=(inner if prefix=='disc_bore' else outside)*math.sin(math.pi/segments)+.00008
        put=geom if contact else visual
        put(body,f'{prefix}_{i}','box',material,pos=[*p,(top+bottom)/2],
            size=[half_len,(outside-inner)/2,(top-bottom)/2],
            euler=[0,0,angle+math.pi/2])

def capsule(body,name,p1,p2,r,mat,contact=False):
    return (geom if contact else visual)(body,name,'capsule',mat,size=[r],fromto=[*p1,*p2])

def station(layout=None):
    disc_start=DISC_START.copy()
    ring_start=RING_START.copy()
    tool_start=TOOL_START.copy()
    yaw=0.
    if layout is not None:
        disc_start[:2]+=[layout.rotor_dx,layout.rotor_dy]
        ring_start[:2]+=[layout.ring_dx,layout.ring_dy]
        yaw=layout.tool_yaw
        tool_start[:2]+=xy(.116,yaw)-[.116,0.]
    root=Element('mujoco',model='Bicycle rotor reference run')
    el(root,'compiler',angle='radian',autolimits='true')
    el(root,'option',timestep=.002,integrator='implicitfast',cone='elliptic',impratio=10,
       iterations=45, noslip_iterations=2,gravity=[0,0,-9.81])
    el(root,'size',memory='96M')
    default=el(root,'default')
    el(default,'geom',friction=[1.0,.004,.0001],solref=[.006,1],solimp=[.94,.99,.001],condim=3)
    vis=el(root,'visual')
    el(vis,'global',offwidth=W,offheight=H,azimuth=92,elevation=-28)
    el(vis,'headlight',ambient=[.35,.35,.35],diffuse=[.58,.58,.58],specular=[.15,.15,.15])
    el(vis,'quality',shadowsize=1024,offsamples=2)
    assets=el(root,'asset')
    el(assets,'texture',name='studio',type='skybox',builtin='gradient',rgb1=[.43,.52,.57],rgb2=[.76,.80,.78],width=128,height=768)
    colors={'oak':(.74,.59,.40),'floor':(.27,.30,.32),'fixture':(.22,.30,.32),
            'tire':(.075,.080,.083),'rim':(.31,.33,.33),'spokes':(.53,.54,.54),
            'hubmat':(.26,.28,.29),'rotorsteel':(.76,.78,.79),'ringmetal':(.18,.20,.20),
            'toolmetal':(.63,.67,.69),'accent':(.76,.45,.14),'mark':(.91,.62,.22)}
    for name,c in colors.items():
        el(assets,'material',name=name,rgba=[*c,1],specular=.36 if name in ('rotorsteel','toolmetal','rim') else .1,shininess=.38)
    w=el(root,'worldbody')
    el(w,'camera',name='overhead',pos=ORIGIN,quat=[1,0,0,0],fovy=FOV_Y)
    el(w,'camera',name='inspection',pos=SIDE_EYE,xyaxes=[*RIGHT,*UP],fovy=FOV_Y)
    el(w,'light',pos=[-.4,-1.0,1.7],dir=[.25,.4,-1],diffuse=[.67,.66,.61],castshadow='true')
    geom(w,'ground','plane','floor',size=[3,3,.04],pos=[0,0,-.61])
    geom(w,'worktop','box','oak',pos=[0,-.035,-.028],size=[.665,.50,.028])
    for i,(x,y) in enumerate(((-.58,-.45),(.58,-.45),(-.58,.38),(.58,.38))):
        visual(w,'leg'+str(i),'box','fixture',pos=[x,y,-.32],size=[.028,.028,.285])
    geom(w,'wheel_stand','cylinder','fixture',pos=[*HUB[:2],.039],size=[.044,.039])
    geom(w,'axle_stand','cylinder','hubmat',pos=[*HUB[:2],.081],size=[.009,.014])
    wheel=el(w,'body',name='wheel',pos=HUB)
    el(wheel,'joint',name='wheel_angle',type='hinge',axis=[0,0,1],damping=.010,frictionloss=.008)
    el(wheel,'inertial',pos=[0,0,0],mass=.80,diaginertia=[.028,.028,.052])
    for i in range(48):
        a=2*math.pi*i/48
        b=2*math.pi*(i+1)/48
        capsule(wheel,f'tire_{i}',[*xy(TYRE_R,a),0],[*xy(TYRE_R,b),0],.019,'tire',True)
        capsule(wheel,f'rim_{i}',[*xy(TYRE_R-.018,a),0],[*xy(TYRE_R-.018,b),0],.0055,'rim')
    for i in range(32):
        a=2*math.pi*i/32
        capsule(wheel,f'spoke_{i}',[*xy(.026,a+.5*(1 if i%2 else -1)),(-.014 if i%2 else .014)],
                [*xy(TYRE_R-.020,a),0],.00125,'spokes',True)
    visual(wheel,'rim_mark','sphere','mark',pos=[TYRE_R,0,.018],size=[.004])
    geom(wheel,'hubbarrel','cylinder','hubmat',size=[.026,.039],pos=[0,0,.014])
    geom(wheel,'hub_shelf','cylinder','hubmat',size=[.030,.005],pos=[0,0,.056])
    geom(wheel,'hub_pilot','cylinder','hubmat',size=[.0120,.012],pos=[0,0,.071])
    for i in range(6):
        a=(i*4+1)*2*math.pi/24
        geom(wheel,f'hub_key_{i}','box','hubmat',pos=[*xy(.0141,a),.0618],size=[.00235,.00085,.0020],euler=[0,0,a])
    # The passive guide rotates relative to the hub. The two coaxial joints are
    # coupled by the thread lead. Only an inserted ring can engage this guide.
    guide=el(wheel,'body',name='thread_guide',pos=[0,0,ENTRY-HUB[2]],gravcomp=1)
    el(guide,'joint',name='thread_rotation',type='hinge',axis=[0,0,1],armature=.00045,damping=.00045,frictionloss=.006)
    el(guide,'joint',name='thread_travel',type='slide',axis=[0,0,1],damping=.08)
    el(guide,'inertial',pos=[0,0,0],mass=.008,diaginertia=[2.4e-6,2.4e-6,4e-6])
    equality=el(root,'equality')
    el(equality,'joint',name='helical_lead',joint1='thread_travel',joint2='thread_rotation',
       polycoef=[0,THREAD_LEAD/(2*math.pi),0,0,0],solref=[.004,1],solimp=[.9998,.9999,.0001])
    el(equality,'weld',name='thread_engagement',body1='thread_guide',body2='ring',active='false',
       relpose=[0,0,0,1,0,0,0],torquescale=0.048,solref=[.006,1],solimp=[.995,.9998,.0002])
    # Pose of a loose part, with a free joint and independent inertia.
    def loose(name,pos,mass,inertia,com=(0,0,0)):
        body=el(w,'body',name=name,pos=pos)
        el(body,'freejoint',name=name+'_free')
        el(body,'inertial',pos=com,mass=mass,diaginertia=inertia)
        return body
    disc=loose('rotor',disc_start,.105,[.00015,.00015,.00029])
    band(disc,'disc_edge',.059,ROTOR_R,-ROTOR_T/2,ROTOR_T/2,'rotorsteel')
    band(disc,'disc_bore',.0149,.029,-ROTOR_T/2,ROTOR_T/2,'rotorsteel',24)
    for i in range(6):
        a=(i+.5)*2*math.pi/6
        p=xy(.044,a)
        geom(disc,'rotor_web_'+str(i),'box','rotorsteel',pos=[*p,0],euler=[0,0,a],size=[.018,.004,ROTOR_T/2])
    geom(w,'rotor_rest','cylinder','fixture',pos=[*disc_start[:2],.0205],size=[.029,.0205])
    ring=loose('ring',ring_start,.040,[6e-6,6e-6,1.05e-5],(0,0,RING_H/2))
    band(ring,'ring_flange',.0141,RING_R,0,RING_H,'ringmetal',24)
    # Annular lower bearing face. At full travel it must physically press on the rotor.
    # Its bore clears the small support used for presenting the loose part on the bench.
    band(ring,'ring_bearing',.0190,.0225,-BEARING_DROP,0,'ringmetal',24)
    for i in range(12):
        a=2*math.pi*i/12
        visual(ring,'ring_tooth_'+str(i),'box','hubmat',pos=[*xy(.022,a),.008],size=[.0014,.0015,.0004],euler=[0,0,a])
    visual(ring,'ring_index','box','mark',pos=[.0185,0,.0083],size=[.002,.0012,.0004])
    geom(w,'ring_rest','cylinder','fixture',pos=[*ring_start[:2],.012],size=[.017,.012])
    tool=loose('tool',tool_start,.185,[.00004,.00070,.00069],(-.071,0,.019))
    tool.set('quat',fmt([math.cos(yaw/2),0,0,math.sin(yaw/2)]))
    band(tool,'socket',.0258,.030,0,.024,'toolmetal',20)
    geom(tool,'socket_cap','cylinder','toolmetal',pos=[0,0,.027],size=[.030,.003])
    capsule(tool,'tool_handle',[-.0275,0,HANDLE_Z],[-.200,0,HANDLE_Z],.0075,'toolmetal',True)
    for i,x in enumerate((-.19,-.045)):
        geom(w,'tool_rest_'+str(i),'box','fixture',pos=[TOOL_START[0]+x,TOOL_START[1],.01975],size=[.008,.031,.01975])
    # Return is on the original bench in a discreetly marked zone.
    for i, y in enumerate((-.375,-.307)):
        visual(w,'return_mark_'+str(i),'box','accent',pos=[.114,y,.00025],size=[.123,.0011,.00025])
    spec=mj.MjSpec.from_string(tostring(root,encoding='unicode'))
    bases=[(-.490,.020,0),(.514,.181,math.pi)]
    for side,(bx,by,yaw) in zip(SIDE,bases):
        def component(sub,file):
            part=mj.MjSpec.from_file(str(LAB/sub/file))
            part.meshdir=str(LAB/sub/'assets')
            for body in part.bodies:
                if body!=part.worldbody: body.gravcomp=1
            for key in list(part.keys): part.delete(key)
            return part
        arm=component('universal_robots_ur5e','ur5e.xml')
        spec.attach(arm,frame=spec.worldbody.add_frame(pos=[bx,by,.003],quat=[math.cos(yaw/2),0,0,math.sin(yaw/2)]),prefix=side+'_')
        tip=spec.site(side+'_attachment_site')
        wrist=spec.body(side+'_wrist_3_link')
        flange=wrist.add_body(name=side+'_flange',pos=tip.pos,quat=tip.quat,gravcomp=1)
        grip=component('robotiq_2f85','2f85.xml')
        spec.attach(grip,frame=flange.add_frame(),prefix=side+'_grip_')
        for name in ('base_mount','base'):
            spec.add_exclude(bodyname1=wrist.name,bodyname2=side+'_grip_'+name)
    model=spec.compile()
    for side in SIDE:
        for hand in ('left','right'):
            for n in (1,2):
                gid=model.geom(f'{side}_grip_{hand}_pad{n}').id
                model.geom_condim[gid]=6
                model.geom_friction[gid]=[1.12,.006,.003]
    return model

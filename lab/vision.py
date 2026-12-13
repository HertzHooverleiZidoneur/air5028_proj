"""Segmentation, shape checks and metric observations from a calibrated overhead RGB-D sensor.
This module has no access to MuJoCo, seeds, scene placement or masks from the simulator.
"""
from dataclasses import dataclass
import numpy as np
from scipy import ndimage
from scene_setup import ORIGIN, H, W, FL

class Unobserved(ValueError):
    pass

@dataclass
class Reading:
    rotor: np.ndarray
    ring: np.ndarray
    tool: np.ndarray
    yaw: float
    radius: float
    inner: float
    quality: dict

def project(pos):
    x,y,z=pos
    f=FL/(ORIGIN[2]-z)
    return np.array([W/2-.5+(x-ORIGIN[0])*f,H/2-.5-(y-ORIGIN[1])*f])

def backproject(v,u,z):
    return np.stack([u+.5-W/2,H/2-.5-v],axis=-1)*np.expand_dims((ORIGIN[2]-z)/FL,-1)+ORIGIN[:2]

def choose(mask,min_area):
    lab,count=ndimage.label(mask)
    if count==0:
        raise Unobserved("no visible metal surface")
    size=np.bincount(lab.ravel())[1:]
    if size.max()<min_area:
        raise Unobserved("too little visible area")
    return np.nonzero(lab==1+size.argmax())

def circle(points, nominal, part):
    center=points.mean(axis=0)
    for _ in range(3):
        delta=points-center
        # Keep the outer envelope in each occupied sector, ignoring holes, inner edges and indices.
        angles=(np.arctan2(delta[:,1],delta[:,0])+np.pi)/(2*np.pi)
        bins=(angles*96).astype(int)%96
        radii=np.linalg.norm(delta,axis=1)
        ids=np.lexsort((-radii,bins))
        boundary=points[ids[np.r_[True,np.diff(bins[ids])!=0]]]
        if len(boundary)<91:
            raise Unobserved(part+": incomplete edge")
        A=np.column_stack([2*boundary,np.ones(len(boundary))])
        x,y,c=np.linalg.lstsq(A,np.sum(boundary**2,axis=1),rcond=None)[0]
        center=np.array([x,y])
    r=np.linalg.norm(boundary-center,axis=1)
    if abs(r.mean()-nominal)>.0018 or r.std()>.00085:
        raise Unobserved(part+": inconsistent circle")
    return center,float(r.mean()),float(r.std())

def detect(rgb,depth):
    if rgb.shape!=(H,W,3) or depth.shape!=(H,W):
        raise ValueError('Uncalibrated image dimensions')
    height=ORIGIN[2]-depth
    neutral=np.ptp(rgb,axis=2)<51
    quality={}
    def part(key,z0,r0,coverage,base):
        try:
            v,u=choose((abs(height-z0)<.0011)&neutral,coverage)
        except Unobserved as exc:
            raise Unobserved(key+": "+str(exc)) from exc
        z=float(np.median(height[v,u]))
        points=backproject(v,u,z)
        center,radius,residual=circle(points,r0,key)
        quality[key]=dict(visible_pixels=len(u),circle_residual_mm=residual*1000)
        return np.r_[center,z-base],radius,points
    rotor,r,plate=part('rotor',.044,.078,21500,.0015)
    ring,_,_=part('ring',.032,.023,1740,.008)
    # Only the top lid of the socket is planar. Remove the handle with a tight height band.
    v,u=choose((abs(height-.055)<.00031)&neutral,4400)
    z=float(np.median(height[v,u]))
    head_points=backproject(v,u,z)
    center,_,res=circle(head_points,.030,'socket')
    tool=np.r_[center,z-.030]
    # Use an elongated patch of the cylindrical handle to measure yaw. The socket fixes its sign.
    v,u=np.nonzero((height>.049)&(height<.0553)&neutral)
    xy=backproject(v,u,height[v,u])
    radius=np.linalg.norm(xy-center,axis=1)
    handle=xy[(radius>.040)&(radius<.192)]
    if len(handle)<1800:
        raise Unobserved("no handle")
    p=handle.mean(axis=0)
    val,vec=np.linalg.eigh(np.cov(handle.T))
    axis=vec[:,-1]
    if np.dot(center-p,axis)<0:
        axis=-axis
    if val[1]<35*val[0] or abs((p-center)@vec[:,0])>.0025:
        raise Unobserved("invalid socket to handle alignment")
    angle=float(np.arctan2(axis[1],axis[0]))
    quality['tool']=dict(visible_pixels=len(u),circle_residual_mm=res*1000,handle_pixels=len(handle))
    # Infer material band inner edge from the transition in angular occupancy.
    q=plate-rotor[:2]
    radius=np.linalg.norm(q,axis=1)
    rbins=np.linspace(.045,.073,57)
    counts=np.histogram(radius,bins=rbins)[0]
    fill=counts*((ORIGIN[2]-rotor[2]-.0015)/FL)**2/(np.pi*np.diff(rbins**2))
    inner=rbins[np.argmax(fill>.65)]
    if not .055<inner<.063:
        raise Unobserved('no continuous gripping band')
    return Reading(rotor,ring,tool,angle,r,float(inner),quality)

def track_disc(rgb,depth,guess,overhead=False):
    """Robustly fit a top face and the visible outer lip, even when a finger covers one side."""
    from scene_setup import SIDE_EYE,SIDE_AXES
    from scipy.spatial.transform import Rotation
    bright=(np.min(rgb,axis=2)>125)&(np.ptp(rgb,axis=2)<42)&np.isfinite(depth)
    vv,uu=np.nonzero(bright)
    z=depth[vv,uu]
    if overhead:
        xyz=np.column_stack((backproject(vv,uu,ORIGIN[2]-z),ORIGIN[2]-z))
    else:
        rays=np.column_stack([(uu+.5-W/2)/FL,(H/2-.5-vv)/FL,np.ones(len(uu))])
        xyz=SIDE_EYE+(rays@SIDE_AXES)*z[:,None]
    xyz=xyz[np.linalg.norm(xyz-guess,axis=1)<.104]
    if len(xyz)<950:raise Unobserved('plate occluded')
    # Separate the top face from visible side walls.
    active=xyz
    for threshold in (.0018,.00065,.00045):
        bar=active.mean(axis=0)
        normal=np.linalg.eigh(np.cov(active.T))[1][:,0]
        normal*=1 if normal[2]>0 else -1
        active=xyz[np.abs((xyz-bar)@normal)<threshold]
        if len(active)<900:raise Unobserved('no planar surface')
    if normal[2]<.88:raise Unobserved('steep or flipped rotor')
    a=np.cross([0,0,1],normal)
    rotation=Rotation.from_rotvec(a*np.arccos(min(1.,normal[2]))/max(1.e-9,np.linalg.norm(a))).as_matrix()
    # Outer diameter is known. The point cloud can cover only a small arc in the overhead view.
    uv=((active-bar)@rotation)[:,:2]
    c=((guess-bar)@rotation)[:2]
    for _ in range(6):
        rel=uv-c
        r=np.linalg.norm(rel,axis=1)
        bins=((np.arctan2(rel[:,1],rel[:,0])+np.pi)*120/(2*np.pi)).astype(int)%120
        idx=np.lexsort((-r,bins))
        edge=idx[np.r_[True,np.diff(bins[idx])!=0]]
        edge=edge[r[edge]>.073]
        if len(edge)<18:raise Unobserved('not enough plate arc')
        error=r[edge]-.07785
        weight=1./np.maximum(.00055,abs(error))
        dirs=rel[edge]/r[edge,None]
        c+=np.linalg.lstsq(dirs*weight[:,None],error*weight,rcond=None)[0]
    if np.median(abs(error))>.0012:raise Unobserved('poor plate fit')
    center=bar+rotation@np.r_[c,-.0015]
    return center,rotation,len(active)

def locate_hub(depth):
    """Find the top of the exposed central pilot in an oblique depth frame."""
    from scene_setup import SIDE_EYE, SIDE_AXES
    u,v=np.meshgrid(np.arange(W),np.arange(H))
    z=SIDE_EYE[2]+depth*(SIDE_AXES[2,2]+SIDE_AXES[1,2]*((H/2-.5-v)/FL))
    # Broad work volume, no object masks or reference translation supplied.
    mask=np.abs(z-.190)<.00042
    v,u=np.nonzero(mask)
    rays=np.column_stack([(u+.5-W/2)/FL,(H/2-.5-v)/FL,np.ones(len(u))])
    points=SIDE_EYE+(rays@SIDE_AXES)*depth[v,u,None]
    p=points[(points[:,0]>.0)&(points[:,0]<.34)&(points[:,1]>-.022)&(points[:,1]<.25)]
    if len(p)<210:raise Unobserved('no axle cap')
    mid=np.median(p[:,:2],axis=0)
    q=p[np.linalg.norm(p[:,:2]-mid,axis=1)<.014]
    if len(q)<220 or np.ptp(q[:,0])<.020 or np.ptp(q[:,1])<.019:
        raise Unobserved('axle not fully visible')
    xy=np.mean(q[:,:2],axis=0)
    # Avoid letting the near-side vertical wall bias the fit along the optical axis.
    edge=q[:,:2]-xy
    valid=np.abs(edge[:,0])<.010
    xx=edge[valid,0]
    heights=edge[valid,1]
    b=np.minimum(1.,np.maximum(0.,.012**2-xx**2))
    xy[1]+=.5*(np.quantile(heights+np.sqrt(b),.025)+np.quantile(heights-np.sqrt(b),.975))
    return np.r_[xy,np.median(q[:,2])-.083]

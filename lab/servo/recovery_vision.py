"""RGB-D geometry fallback for a tool whose top fiducials face the table.
No simulator segmentation, object IDs or true poses are used.
"""
import numpy as np
from observe import Part, Blind


def table_tool(frame, height=.030, orientation_hint=None):
    # Neutral steel, calibrated recovery bay, physical heights above worktop.
    # The fixture is blue-grey and rejected by the chroma gate.
    h,w=frame.depth.shape
    v,u=np.indices((h,w))
    dep=frame.depth
    rays=np.stack([(u+.5-w/2)/frame.f,(h/2-v-.5)/frame.f,-np.ones_like(dep)],axis=-1)
    xyz=frame.eye+(rays*dep[...,None])@frame.axes.T
    neutral=np.ptp(frame.rgb.astype(float),axis=2)<28
    bright=np.min(frame.rgb,axis=2)>105
    roi=(xyz[...,0]>.00)&(xyz[...,0]<.34)&(xyz[...,1]>-.45)&(xyz[...,1]<-.18)
    points=xyz[neutral&bright&roi&np.isfinite(dep)]
    # Upside-down socket's open rim is at 30 mm; handle lies at 8 mm.
    rim=points[(points[:,2]>height-.006)&(points[:,2]<height+.006)]
    if len(rim)<100:raise Blind('no inverted socket rim')
    top=float(np.median(rim[:,2]))
    rim=rim[abs(rim[:,2]-top)<.002]
    center=rim[:,:2].mean(axis=0)
    for _ in range(8):
        delta=rim[:,:2]-center
        radii=np.linalg.norm(delta,axis=1)
        keep=(radii>.019)&(radii<.036)
        if keep.sum()<80:raise Blind('incomplete socket geometry')
        J=delta[keep]/radii[keep,None]
        center+=np.linalg.lstsq(J,radii[keep]-.028, rcond=None)[0]
    if orientation_hint is not None:
        return Part(np.r_[center,top], orientation_hint)
    metal=points[(points[:,2]>top-.024)&(points[:,2]<top-.011)]
    dist=np.linalg.norm(metal[:,:2]-center,axis=1)
    handle=metal[(dist>.045)&(dist<.195)]
    if len(handle)<120:raise Blind('no separated tool handle')
    mean=handle[:,:2].mean(axis=0)
    vals,vec=np.linalg.eigh(np.cov(handle[:,:2].T));axis=vec[:,-1]
    if vals[-1]<15*max(vals[0],1e-10):raise Blind('handle geometry not elongated')
    if np.dot(center-mean,axis)<0:axis=-axis
    x=np.r_[axis,0.];z=np.array([0.,0.,-1.]);r=np.column_stack((x,np.cross(z,x),z))
    return Part(np.r_[center,top],r)

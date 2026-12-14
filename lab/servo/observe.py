"""RGB-D and FK in, estimated poses out. No simulation API or object IDs."""
from dataclasses import dataclass
import numpy as np
from scipy.ndimage import label, find_objects
from optics_config import CAMERAS, DOTS, PAIR, TOOL, extrinsic

class Blind(Exception):
    pass

def yaw(rot):
    return np.arctan2(rot[1,0],rot[0,0])

def rz(angle):
    c,s = np.cos(angle),np.sin(angle)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])

def wrap(angle):
    return np.arctan2(np.sin(angle),np.cos(angle))

@dataclass
class Part:
    p: np.ndarray
    r: np.ndarray
    @property
    def theta(self):
        return yaw(self.r)

class Frame:
    def __init__(self, key, fk, rgb, depth):
        self.eye, self.axes = extrinsic(key, fk)
        self.h,self.w = depth.shape
        self.f = .5*self.h/np.tan(np.deg2rad(.5*CAMERAS[key][1]))
        self.depth = depth
        self.rgb = rgb
        self.labels = np.zeros(depth.shape, dtype='uint8')
        for i in range(3):
            ch = rgb[:,:,i]
            self.labels |= ((ch > 115).astype('uint8') << i)
            self.labels[(ch >= 75)&(ch <= 115)] |= 8
        self.centres = {}

    def dots(self, colour, required=1):
        code = sum(c*2**i for i,c in enumerate(DOTS[colour]))
        ids,_ = label(self.labels == code)
        pts = []
        uv = []
        for i,sl in enumerate(find_objects(ids), 1):
            mask = ids[sl]==i
            if min(mask.shape)<4 or mask.sum()<14 or np.mean(mask)<.49:
                continue
            rr,cc = np.nonzero(mask)
            v,u = rr.mean(),cc.mean()
            core = (rr-v)**2+(cc-u)**2 < (.35*min(mask.shape))**2
            z = np.nanmedian(self.depth[sl][rr[core],cc[core]])
            if not np.isfinite(z) or z <= 0:
                continue
            # Reject tiny patches and unrelated coloured surfaces by metric area.
            diameter = 2*z/self.f*np.sqrt(len(rr)/np.pi)
            if not .0035 < diameter < .0059:
                continue
            v += sl[0].start+.5
            u += sl[1].start+.5
            uv.append([u,v])
            pts.append(self.eye + self.axes @ (z*np.array([(u-self.w/2)/self.f,
                                                          (self.h/2-v)/self.f,-1.])))
        self.centres[colour] = uv
        if len(pts)!=required:
            raise Blind(f'{colour}: expected {required} dots, saw {len(pts)}')
        return np.array(pts)

    def pair(self, part):
        plus,minus,r,z = PAIR[part]
        p,q = self.dots(plus)[0],self.dots(minus)[0]
        v = p-q
        if abs(np.linalg.norm(v)-2*r)>.0008 or abs(v[2])>.0015:
            raise Blind(f'{part}: pair inconsistent')
        return Part((p+q)*.5-[0,0,z],rz(np.arctan2(v[1],v[0])))

    def socket(self, min_up=.980):
        pts = np.vstack((self.dots('lime'), self.dots('blue',3)))
        center = pts.mean(axis=0)
        vec = pts-center
        a = np.arctan2(vec[:,1],vec[:,0])
        pts = pts[np.argsort((a-a[0])%(2*np.pi))]
        # Fit SO(3) to physically visible tool dots with known spacing.
        X = TOOL-TOOL.mean(axis=0)
        u,_,vh = np.linalg.svd((pts-center).T@X)
        R = u@np.diag([1,1,np.linalg.det(u@vh)])@vh
        residual = np.linalg.norm(pts-center-X@R.T,axis=1).max()
        if residual>.0006 or R[2,2]<min_up:
            raise Blind(f'poor tool fit {residual*1000:.2f} mm')
        return Part(center-R@TOOL.mean(axis=0),R)

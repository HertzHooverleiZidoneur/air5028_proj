"""Local optical test fixture. Parent benchmark files stay unchanged."""
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from optics_config import WRIST_R, WRIST_P, CAMERAS, DOTS, N, PAIR, TOOL

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE))
import station as base
from appearance import configure, enhanced

def build(layout=None, opaque=False):
    # Decorate the XML generator before compilation. All dots are rendered solids
    # with collisions disabled. Inertias are explicit in the parent station.
    original = base.geom
    def dot(part, colour, point, radius=.00225):
        x,y,z = point
        base.el(part, 'geom', type='cylinder', pos=[x,y,z-.00012],
                size=[radius,.00012], rgba=[*DOTS[colour],1], contype=0, conaffinity=0)
    def decorate(b, name, typ, mat, **kw):
        if name == 'ground':
            for key,(eye,deg) in CAMERAS.items():
                base.el(b, 'camera', name=key, pos=eye, quat=[1,0,0,0], fovy=deg)
        if name in ('ring_index','hub_pilot'):
            part = 'ring' if name == 'ring_index' else 'hub'
            plus,minus,r,z = PAIR[part]
            dot(b, plus, [r,0,z])
            dot(b, minus, [-r,0,z])
            if part == 'ring':
                return  # replace original visual-only yellow index
        if name == 'socket_cap':
            for i,point in enumerate(TOOL):
                dot(b,'lime' if i==0 else 'blue',point,.00245)
            if not opaque:
                # Real opening through the annular top, including collisions.
                return base.band(b,'cap_rim',.0238,.030,.024,.030,'toolmetal',32)
        return original(b,name,typ,mat,**kw)
    original_xml = base.tostring
    def styled_xml(root, **kwargs):
        configure(root)
        return original_xml(root, **kwargs)
    with patch.object(base,'geom',decorate), patch.object(base,'tostring',styled_xml):
        m = base.station(layout)
    site = m.site('assembly_grip_pinch')
    assert np.allclose(site.quat,[1,0,0,0])
    eye = m.camera('wrist').id
    m.cam_bodyid[eye] = site.bodyid[0]
    m.cam_pos[eye] = site.pos + WRIST_P
    m.cam_quat[eye] = np.roll(Rotation.from_matrix(WRIST_R).as_quat(), 1)
    m.vis.map.znear = .001
    return m

class Cameras:
    def __init__(self,m,seed,n=N):
        self.scene = mj.Renderer(m, height=n, width=n, max_geom=2200)
        self.rng = np.random.default_rng(seed+12314)

    def capture(self,d,key):
        rend = self.scene
        rend.update_scene(d,camera=key)
        rend.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=enhanced()
        rgb = rend.render().copy()
        rend.enable_depth_rendering()
        try:
            dep = rend.render().copy()
        finally:
            rend.disable_depth_rendering()
        dep += self.rng.normal(0,.00013,dep.shape).astype(np.float32)
        rgb = np.clip(rgb.astype(np.int16)+self.rng.normal(0,1.5,rgb.shape).round().astype(np.int16),0,255).astype('uint8')
        return rgb,dep

    def close(self):
        self.scene.close()

"""Stage-mounted MuJoCo RGB-D camera. Nothing uses geom IDs or segmentation buffers."""
import os
os.environ.setdefault('MUJOCO_GL','egl')
os.environ.setdefault('PYOPENGL_PLATFORM','egl')
os.environ.setdefault('EGL_PLATFORM','surfaceless')
os.environ.setdefault('LP_NUM_THREADS','1')
import mujoco as mj
from scene_setup import H,W

def sense(m,d,camera="overhead"):
    with mj.Renderer(m,height=H,width=W,max_geom=2200) as renderer:
        renderer.update_scene(d,camera=camera)
        rgb=renderer.render().copy()
        renderer.enable_depth_rendering()
        depth=renderer.render().copy()
    return rgb,depth


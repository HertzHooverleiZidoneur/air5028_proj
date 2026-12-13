"""A/B renders, physics equality and existing perception regression on saved states.

Run from the repository root with the simulation dependencies installed:
MUJOCO_GL=glfw PYOPENGL_PLATFORM=darwin python tools/check_appearance.py
Use EGL instead on Linux. No archived evidence is modified.
"""
import os
os.environ.setdefault('MUJOCO_GL', 'glfw' if __import__('sys').platform=='darwin' else 'egl')
os.environ.setdefault('PYOPENGL_PLATFORM', 'darwin' if __import__('sys').platform=='darwin' else 'egl')
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'lab/servo'), str(ROOT/'lab')]
import argparse, json
import numpy as np
import mujoco as mj
from PIL import Image, ImageDraw, ImageFont
from rig import build, Cameras
from scene_setup import draw_setup
from observe import Frame
from policy import Measurement
from replay import pose
from cameras import OVERVIEW


def models(seed=30):
    result=[]
    for style in ('legacy','workshop'):
        os.environ['BIKE_APPEARANCE']=style
        result.append(build(draw_setup(seed)))
    return result


def check_physics(a,b,q):
    allowed=('mat_', 'tex_', 'light_', 'name_')
    # Every exposed model array except rendering assets and packed name offsets.
    checked=[]
    for name in dir(a):
        x=getattr(a,name)
        if name.startswith('_') or not isinstance(x,np.ndarray) or name.startswith(allowed) or name in ('names','names_map'):
            continue
        y=getattr(b,name)
        if x.dtype.kind in 'biufc':
            assert np.array_equal(x,y), name
            checked.append(name)
    for kind in ('body','joint','geom','site','camera','actuator','sensor','equality'):
        count=getattr(a, 'n'+{'joint':'jnt','camera':'cam','equality':'eq','actuator':'u'}.get(kind,kind))
        assert [getattr(a,kind)(i).name for i in range(count)] == [getattr(b,kind)(i).name for i in range(count)]
    for field in dir(a.opt):
        if field.startswith('_'):continue
        x,y=getattr(a.opt,field),getattr(b.opt,field)
        if isinstance(x,(float,int,np.ndarray)):
            assert np.array_equal(x,y), 'opt.'+field
    # Step identical states/controls, not just compare compile-time constants.
    for state in q:
        da,db=mj.MjData(a),mj.MjData(b)
        for m,d in ((a,da),(b,db)):
            d.qpos[:]=state
            mj.mj_forward(m,d)
            mj.mj_step(m,d,nstep=20)
        np.testing.assert_array_equal(da.qpos,db.qpos)
        np.testing.assert_array_equal(da.qvel,db.qvel)
    return dict(equal_model_arrays=len(checked),dynamics_states=len(q),steps_per_state=20)


def render(m,q,camera,w=960,h=640,shadows=True):
    d=mj.MjData(m);d.qpos[:]=q;mj.mj_forward(m,d)
    with mj.Renderer(m,width=w,height=h,max_geom=2200) as r:
        r.update_scene(d,camera=camera)
        r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=shadows
        return Image.fromarray(r.render())


def comparisons(out,a,b,z):
    font_path='/System/Library/Fonts/Supplemental/Arial.ttf'
    try: font=ImageFont.truetype(font_path,24)
    except OSError: font=ImageFont.load_default(size=24)
    specs=[('overview',24,'overview'),('tool-handoff',66,'detail'),('wrist-alignment',81,'wrist'),('finished-assembly',119,'detail')]
    for name,t,view in specs:
        q=z['qpos'][np.argmin(abs(z['time']-t))]
        panels=[]
        for i,m in enumerate((a,b)):
            if view=='overview':
                pose(m,'inspection',*OVERVIEW);cam='inspection'
            elif view=='detail':
                pose(m,'inspection',[.60,-.80,.76],[.10,-.02,.19],38);cam='inspection'
            else: cam='wrist'
            # Original replay disabled shadows; workshop applies its real sensor/render setting.
            im=render(m,q,cam,shadows=bool(i))
            im.save(out/f'{name}-{("before","after")[i]}.png')
            panel=Image.new('RGB',(960,692),'#15222b');panel.paste(im,(0,52))
            ImageDraw.Draw(panel).text((22,14),f'{("BEFORE | Original","AFTER | Workshop")[i]}    t={float(z["time"][np.argmin(abs(z["time"]-t))]):.2f}s',font=font,fill='white')
            panels.append(panel)
        canvas=Image.new('RGB',(1920,692));canvas.paste(panels[0]);canvas.paste(panels[1],(960,0))
        canvas.save(out/f'{name}-comparison.png')


def perception(folder):
    record=json.loads((folder/'result.json').read_text())
    z=np.load(folder/'states.npz')
    m=build(draw_setup(record['seed'])); d=mj.MjData(m)
    cam=Cameras(m,record['seed']); errors=[]; failures=[]
    try:
        for row,q in zip(record['observations'],z['samples']):
            if 'offset_mm' not in row:continue
            d.qpos[:]=q;mj.mj_forward(m,d)
            site=d.site('assembly_grip_pinch')
            rgb,dep=cam.capture(d,'wrist')
            try:
                f=Frame('wrist',(site.xpos.copy(),site.xmat.reshape(3,3).copy()),rgb,dep)
                v=Measurement(f.socket(),f.pair('ring'),f.pair('hub'))
                tool,ring,hub=[d.body(n) for n in ('tool','ring','wheel')]
                error=abs(v.offset*1000 - np.linalg.norm((tool.xpos-ring.xpos)[:2])*1000)
                errors.append(float(error))
            except Exception as e: failures.append(dict(name=row['name'],error=str(e)))
    finally:cam.close()
    return dict(seed=record['seed'],frames=len(errors)+len(failures),failures=failures,max_offset_error_mm=max(errors,default=None))


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,default=ROOT/'runs/visual-acceptance');ap.add_argument('--all-seeds',action='store_true');a=ap.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    folder=ROOT/'lab/servo/evidence/full_30_offset';z=np.load(folder/'states.npz')
    old,new=models();result=check_physics(old,new,z['checkpoints'])
    comparisons(a.out,old,new,z)
    os.environ['BIKE_APPEARANCE']='workshop'
    paths=[folder]
    if a.all_seeds:paths += [ROOT/'lab/servo/evidence/recheck'/str(i) for i in range(40,50)]
    result['perception']=[perception(p) for p in paths]
    (a.out/'appearance-check.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
    assert not any(r['failures'] for r in result['perception']), 'Perception regression'
    assert all(r['max_offset_error_mm']<.5 for r in result['perception']), 'Offset accuracy regression'

if __name__=='__main__':main()

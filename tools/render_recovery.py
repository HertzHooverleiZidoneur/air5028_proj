"""Render uninterrupted logged dynamics at 1x, with recovery/fault annotations."""
import os,sys
os.environ.setdefault('MUJOCO_GL','glfw' if sys.platform=='darwin' else 'egl')
os.environ.setdefault('PYOPENGL_PLATFORM','darwin' if sys.platform=='darwin' else 'egl')
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'lab/servo'),str(ROOT/'lab')]
import argparse,json,subprocess
import numpy as np
import mujoco as mj
from PIL import Image,ImageDraw,ImageFont
from rig import build
from scene_setup import draw_setup
from replay import pose
from cameras import OVERVIEW


def main():
 ap=argparse.ArgumentParser();ap.add_argument('run',type=Path);ap.add_argument('out',type=Path);ap.add_argument('--start',type=float,default=0);ap.add_argument('--end',type=float);a=ap.parse_args()
 r=json.loads((a.run/'result.json').read_text());z=np.load(a.run/'states.npz');m=build(draw_setup(r['seed']));d=mj.MjData(m)
 pose(m,'inspection',*OVERVIEW)
 pose(m,'bay',[.56,-1.05,.85],[.10,-.27,.14],42)
 big=mj.Renderer(m,width=850,height=560,max_geom=2200);small=mj.Renderer(m,width=370,height=370,max_geom=2200)
 fontpath='/System/Library/Fonts/Supplemental/Arial.ttf'
 if not Path(fontpath).exists():fontpath='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
 font=lambda n:ImageFont.truetype(fontpath,n)
 import imageio_ffmpeg
 ff=os.getenv('FFMPEG',imageio_ffmpeg.get_ffmpeg_exe())
 a.out.parent.mkdir(parents=True,exist_ok=True)
 events=sorted(r.get('fault',{}).get('events',[])+r.get('recovery',{}).get('events',[]),key=lambda e:e['sim_s'])
 stages=['Ready','Disc handoff','Seat disc','Place lockring','Tool pickup / recovery','Align socket','Tighten lockring','Return tool']
 finish=min(r['sim_s'],a.end or r['sim_s'])
 times=np.arange(a.start,finish,1/12)
 cmd=[ff,'-v','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','12','-i','-','-an','-c:v','libx264','-preset','fast','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',str(a.out)]
 try:
  with subprocess.Popen(cmd,stdin=subprocess.PIPE) as proc:
   for idx,t in enumerate(times):
    i=min(len(z['time'])-1,max(0,int(np.searchsorted(z['time'],t,side='right')-1)))
    d.qpos[:]=z['qpos'][i];mj.mj_forward(m,d)
    im=Image.new('RGB',(1280,720),'#11212c');draw=ImageDraw.Draw(im)
    draw.text((24,16),'TOOL DROP RECOVERY | Physics simulation',font=font(28),fill='white')
    draw.text((24,53),f"Seed {r['seed']}  |  1.0x  |  Recorded simulation states, no reset  |  t={t:06.2f}s",font=font(18),fill='#b8cbd5')
    big.update_scene(d,camera='inspection');im.paste(Image.fromarray(big.render()),(20,88))
    small.update_scene(d,camera='bay');im.paste(Image.fromarray(small.render()),(890,110))
    draw.text((890,85),'Tool bay close-up',font=font(18),fill='white')
    stage=int(z['step'][i]);draw.text((24,655),f'{stage}/7  {stages[stage]}',font=font(24),fill='#ffd06b')
    label=str(z['label'][i]);draw.text((24,690),label[:90],font=font(17),fill='white')
    seen=[e for e in events if e['sim_s']<=t]
    draw.text((890,500),'Latest event',font=font(19),fill='#b8cbd5')
    if seen:
     e=seen[-1]; name=e['event'].replace('_',' ')
     words=name.split();lines=['']
     for word in words:
      if len(lines[-1])+len(word)>24:lines.append('')
      lines[-1]+=(' ' if lines[-1] else '')+word
     for j,line in enumerate(lines):draw.text((890,532+j*28),line,font=font(21),fill='#84e0cc')
     draw.text((890,615),f"Event at {e['sim_s']:.2f}s",font=font(18),fill='white')
    if t>finish-.6:
     draw.text((890,653),'PASS: 7 stages + settled' if r['passed'] and r.get('independent',{}).get('settled') else 'STOP: recovery disabled / failed',font=font(17),fill='#84e0cc' if r['passed'] else '#ff9b89')
    proc.stdin.write(im.tobytes())
    if idx%240==0:print('rendered',idx,'/',len(times),flush=True)
   proc.stdin.close()
   if proc.wait():raise RuntimeError('ffmpeg failed')
 finally:big.close();small.close()
 print(a.out,flush=True)

if __name__=='__main__':main()

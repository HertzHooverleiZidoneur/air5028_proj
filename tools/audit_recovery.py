"""Independent post-run evidence: real free fall, optical error, success, contacts."""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'lab/servo'),str(ROOT/'lab')]
import numpy as np
import mujoco as mj
from rig import build
from scene_setup import draw_setup
from verify_optical import check,contacts


def audit(folder):
 r=json.loads((folder/'result.json').read_text());z=np.load(folder/'states.npz')
 m=build(draw_setup(r['seed']));d=mj.MjData(m)
 result=dict(seed=r['seed'],passed=bool(r['passed'] and r.get('independent',{}).get('settled')))
 events=r['recovery']['events'];fault=r['fault']['events']
 if fault:
  release=next(e['sim_s'] for e in fault if e['event']=='ACTUATOR_RELEASE')
  confirmed=next((e for e in events if e['event']=='DROP_CONFIRMED'),None)
  t1=confirmed['sim_s'] if confirmed else release+2
  heights=[]
  for i in np.where((z['time']>=release-.1)&(z['time']<=t1))[0]:
   d.qpos[:]=z['qpos'][i];mj.mj_forward(m,d);heights.append(float(d.body('tool').xpos[2]))
  result['physical_drop_mm']=1000*(max(heights)-min(heights))
  assert result['physical_drop_mm']>40,'No substantial physical drop'
  if confirmed:
   i=abs(z['time']-confirmed['sim_s']).argmin();d.qpos[:]=z['qpos'][i];mj.mj_forward(m,d)
   result['relocalization_error_mm']=float(np.linalg.norm(d.body('tool').xpos-confirmed['position'])*1000)
   result['detection_latency_s']=next(e['sim_s'] for e in events if e['event']=='PAD_LOSS')-release
  result['outcome']=r['recovery']['outcome']
 if result['passed']:
  result['independent']=check(folder)
 else:
  count,cross,wheel=contacts(m,z['qpos']);result.update(frames=count,cross_frames=cross,arm_wheel_frames=wheel)
 result['stop']=r['stop']
 return result

if __name__=='__main__':
 ap=argparse.ArgumentParser();ap.add_argument('runs',type=Path,nargs='+');ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
 rows=[dict(run=str(p),**audit(p)) for p in a.runs]
 a.out.write_text(json.dumps(rows,indent=2,default=float));print(json.dumps(rows,indent=2,default=float))

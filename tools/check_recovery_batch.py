"""Fresh paired runs: no fault, fault without recovery, fault with recovery."""
import os,sys,json,hashlib,argparse,subprocess
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
ROOT=Path(__file__).resolve().parents[1]
def main():
 ap=argparse.ArgumentParser();ap.add_argument('out',type=Path);ap.add_argument('--seeds',nargs='+',type=int,default=[30,31,32]);ap.add_argument('--jobs',type=int,default=2);a=ap.parse_args();a.out.mkdir(parents=True,exist_ok=False)
 files=list((ROOT/'lab').glob('*.py'))+list((ROOT/'lab/servo').glob('*.py'))
 (a.out/'manifest.json').write_text(json.dumps(dict(seeds=a.seeds,sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}),indent=2))
 def run(job):
  seed,mode=job;folder=a.out/f'{seed}-{mode}';env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1');env.setdefault('MUJOCO_GL','glfw' if sys.platform=='darwin' else 'egl');env.setdefault('PYOPENGL_PLATFORM','darwin' if sys.platform=='darwin' else 'egl')
  cmd=[sys.executable,'-B',str(ROOT/'lab/servo/recovery_run.py'),str(folder),'--seed',str(seed)]
  if mode=='no-fault':cmd+=['--no-fault']
  elif mode=='disabled':cmd+=['--no-recovery']
  with (a.out/(folder.name+'.log')).open('w') as log:code=subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
  if not (folder/'result.json').exists():return dict(seed=seed,mode=mode,process_exit=code,passed=False)
  r=json.loads((folder/'result.json').read_text());events=r['recovery']['events'];names=[e['event'] for e in events];truth=r['fault']['events']
  passed=bool(r['passed'] and r.get('independent',{}).get('settled') and len(r['steps'])==7)
  row=dict(seed=seed,mode=mode,passed=passed,stop=r['stop'],sim_s=r['sim_s'],detected='DROP_CONFIRMED' in names,recovered='RECOVERED' in names,physical_fault=bool(truth))
  if 'RECOVERED' in names:row['recovery_s']=next(e['sim_s'] for e in events if e['event']=='RECOVERED')-next(e['sim_s'] for e in events if e['event']=='PAD_LOSS')
  print(row,flush=True);return row
 with ThreadPoolExecutor(a.jobs) as pool:rows=list(pool.map(run,[(s,m) for s in a.seeds for m in ['no-fault','disabled','enabled']]))
 (a.out/'summary.json').write_text(json.dumps(rows,indent=2))
 print('summary',a.out/'summary.json')
if __name__=='__main__':main()

"""Paired fresh end-to-end regressions. Does not reuse recorded trajectories."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]

def execute(job):
    out,style,seed,case=job
    folder=out/f'{style}-{seed}-{case}'
    if folder.exists():
        raise FileExistsError(f'Refusing to overwrite {folder}')
    env=dict(os.environ, BIKE_APPEARANCE=style, PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    env.setdefault('MUJOCO_GL','glfw' if sys.platform=='darwin' else 'egl')
    env.setdefault('PYOPENGL_PLATFORM','darwin' if sys.platform=='darwin' else 'egl')
    with (out/(folder.name+'.log')).open('w') as log:
        p=subprocess.run([sys.executable,'-B',str(ROOT/'lab/servo/full.py'),str(folder),'--seed',str(seed),'--case',case],env=env,stdout=log,stderr=subprocess.STDOUT)
    if p.returncode or not (folder/'result.json').exists():
        return dict(style=style,seed=seed,case=case,passed=False,error=f'process exit {p.returncode}')
    r=json.loads((folder/'result.json').read_text())
    valid=bool(r['passed'] and [v['step'] for v in r['steps']]==list(range(1,8)) and r.get('independent',{}).get('settled') and r['audit'].get('turns',0)>=1)
    result=dict(style=style,seed=seed,case=case,passed=valid,steps=len(r['steps']),stop=r['stop'],sim_s=r['sim_s'],missing=sum('missing' in v for v in r['observations']),independent=r.get('independent'),audit=r['audit'])
    print(style,seed,case,valid,r['stop'],flush=True)
    return result

def main():
    ap=argparse.ArgumentParser();ap.add_argument('out',type=Path);ap.add_argument('--jobs',type=int,default=2);ap.add_argument('--seeds',type=int,nargs='+',default=list(range(40,50)));ap.add_argument('--cases',nargs='+',default=['drop']);a=ap.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    sys.path.insert(0,str(ROOT/'lab/servo'))
    from batch_optical import sources
    manifest=dict(seeds=a.seeds,cases=a.cases,sha256=sources(),python=sys.version,platform=sys.platform)
    (a.out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    jobs=[(a.out,style,s,c) for s in a.seeds for c in a.cases for style in ('legacy','workshop')]
    with ThreadPoolExecutor(a.jobs) as pool:results=list(pool.map(execute,jobs))
    (a.out/'results.json').write_text(json.dumps(results,indent=2))
    print('passed',sum(r['passed'] for r in results),'/',len(results))
    assert all(r['passed'] for r in results), 'End-to-end regression: inspect results.json'

if __name__=='__main__':main()

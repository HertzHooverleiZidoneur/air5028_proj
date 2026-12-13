"""One full run per fresh layout. Keep successes and failures, including exceptions."""
from concurrent.futures import ThreadPoolExecutor
import os, json, hashlib, sys, subprocess, argparse
from pathlib import Path
HERE=Path(__file__).resolve().parent

def sources():
    files = [HERE/(s+'.py') for s in ['batch_optical','full','live','flow','policy','observe','optics_config','rig','score']]
    files += [HERE.parent/(s+'.py') for s in ['experiment','run','station','planner','scene_setup','view_sensor','vision']]
    files += [HERE/'appearance.py']
    files += sorted((HERE.parent/'assets/surfaces').glob('*.png'))
    return {os.path.relpath(p,HERE):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}

def launch(pair):
    base,seed=pair
    folder=base/str(seed)
    folder.mkdir()
    with (folder/'log.txt').open('w') as log:
        proc=subprocess.run([sys.executable,'-B',str(HERE/'full.py'),str(folder),'--seed',str(seed),'--case','drop'],
                            stdout=log,stderr=subprocess.STDOUT,
                            env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',LP_NUM_THREADS='1'))
    if proc.returncode:
        print(seed,'error',proc.returncode,flush=True)
    else:
        data=json.loads((folder/'result.json').read_text())
        print(seed,len(data['steps']),data['stop'],data.get('independent',{}).get('settled'),flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    p.add_argument('--jobs',type=int,default=2)
    a=p.parse_args()
    a.folder.mkdir(parents=True,exist_ok=False)
    seeds=list(range(40,50))
    (a.folder/'schedule.json').write_text(json.dumps(dict(seeds=seeds,case='drop',sha256=sources()),indent=2))
    with ThreadPoolExecutor(max_workers=a.jobs) as pool:
        list(pool.map(launch,[(a.folder,i) for i in seeds]))

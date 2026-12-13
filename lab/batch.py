"""Fixed seed list, fresh processes. The same seeds are reused for a first-step-only ablation."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import argparse, hashlib, json, os, subprocess,sys

BASE=Path(__file__).resolve().parent
SEEDS=tuple(range(20,30))

def launch(cfg):
    place,mode,seed=cfg
    where=place/mode/str(seed)
    where.mkdir(parents=True,exist_ok=False)
    with (where/'log.txt').open('w') as log:
        cmd=[sys.executable,'-B',str(BASE/'experiment.py'),str(where),str(seed),'--mode',mode,
             '--until','1' if mode=='once' else '7']
        subprocess.run(cmd,env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',LP_NUM_THREADS='1'),
                       cwd=BASE,stdout=log,stderr=subprocess.STDOUT,check=True)
    rec=json.loads((where/'result.json').read_text())
    print(mode,seed,rec['count'],rec['stop'] or 'ok',flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('output',type=Path)
    p.add_argument('--jobs',type=int,default=2)
    p.add_argument('--modes',nargs='+',default=['retry','once'],choices=['once','retry'])
    args=p.parse_args()
    args.output=args.output.resolve()
    args.output.mkdir(exist_ok=True,parents=True)
    for mode in args.modes:
        directory=args.output/mode
        directory.mkdir(exist_ok=False)
        sources={name:hashlib.sha256((BASE/name).read_bytes()).hexdigest() for name in ['experiment.py','vision.py','view_sensor.py','run.py','scene_setup.py','planner.py','station.py']}
        (directory/'schedule.json').write_text(json.dumps(dict(seeds=SEEDS,stages=7 if mode=='retry' else 1,sources=sources),indent=2))
        with ThreadPoolExecutor(max_workers=args.jobs) as executor:
            list(executor.map(launch,[(args.output,mode,i) for i in SEEDS]))

"""Follow-up experiment on the same cases. It does not overwrite the first batch."""
import argparse,os,hashlib,json,sys,subprocess
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from experiment import Pilot,Stop
from batch import SEEDS,BASE
from station import HANDLE_Z,TOOL_START
from run import zangle,rotz
import math
import numpy as np

class Clearance(Pilot):
    def step4(self):
        a,b=self.a,self.b
        self.stage_start(4,'make room for pickup')
        self.open(b)
        self.raise_hand(b)
        tip,r=self.tcp(b)
        self.move(b,tip+[.100,.050,.018],r,1.30,.35)
        self.reserve_wrist_travel(b)
        self.grip(a,'tool',[-.161,0,HANDLE_Z],math.pi/2)
        p,_=self.pose('tool');self.name='present handle'
        self.held(a,'tool',p+[0,0,.120],np.eye(3),1.5)
        self.held(a,'tool',[.160,-.145,.305],np.eye(3),1.8)
        self.grip(b,'tool',[-.064,0,HANDLE_Z],-math.pi/2)
        self.open(a);self.raise_hand(a);self.name='check receiver tool grip'
        p,_=self.pose('tool');self.held(b,'tool',p+[0,0,.016],np.eye(3),.85)
        p1,_=self.pose('tool');c=self.contact(b,'tool')
        self.check(min(c.values())>.04 and np.linalg.norm(p1-(p+[0,0,.016]))<.014,'receiver did not retain handle')
        self.passed(4,receiver_pad_N=c)

    def move(self,s,target,r=None,duration=1.6,settle=.43):
        if self.stage==7 and s==self.b and self.name=='clear the handle return path':
            # Continue the retreat laterally before the other wrist moves past the wheel.
            target=np.asarray(target)+[.103,.049,.016]
            duration=1.85
        return super().move(s,target,r,duration,settle)

    def held(self,s,n,desired,rdes=None,duration=1.8,settle=.46):
        if self.stage==7 and self.name=='withdraw socket using supply arm':
            # Re-centre before pulling. This late controller uses the simulated tool pose.
            p,r=self.pose(n)
            orientation=rotz(zangle(r))
            xy=self.hub[:2]
            super().held(s,n,[*xy,p[2]+.003],orientation,.54,.25)
            super().held(s,n,[*xy,p[2]+.018],orientation,.60,.22)
            self.check(min(self.sense_pads(s))>.04,'lost grip while extracting socket')
            return super().held(s,n,[*xy,desired[2]],orientation,1.1,settle)
        return super().held(s,n,desired,rdes,duration,settle)

def launch(job):
    root,n=job
    dst=root/'retry'/str(n)
    dst.mkdir(exist_ok=False)
    with (dst/'log.txt').open('w') as f:
        subprocess.run([sys.executable,'-B',str(BASE/'clearance.py'),str(root),'--seed',str(n)],env=dict(os.environ,LP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),stdout=f,stderr=subprocess.STDOUT,check=True)
    rec=json.loads((dst/'result.json').read_text())
    print(n,rec['count'],rec['stop'],flush=True)

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('out',type=Path);ap.add_argument('--seed',type=int);ap.add_argument('--jobs',type=int,default=2)
    args=ap.parse_args()
    if args.seed is not None:
        trial=Clearance(args.out/'retry'/str(args.seed),args.seed,'retry')
        try:
            for i in range(1,8):getattr(trial,'step'+str(i))()
        except Stop as exc:
            trial.stop_reason=str(exc);trial.note('stop',reason=str(exc))
        finally:trial.save()
    else:
        where=args.out.resolve()
        (where/'retry').mkdir(parents=True,exist_ok=False)
        keys=['experiment.py','vision.py','view_sensor.py','run.py','scene_setup.py','planner.py','station.py','clearance.py']
        sources={k:hashlib.sha256((BASE/k).read_bytes()).hexdigest() for k in keys}
        (where/'retry'/'schedule.json').write_text(json.dumps(dict(seeds=SEEDS,stages=7,sources=sources),indent=2))
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            list(pool.map(launch,[(where,n) for n in SEEDS]))

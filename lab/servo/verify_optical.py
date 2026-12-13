"""Independent saved-state checks, including sampled inter-arm contact review."""
from pathlib import Path
import argparse, json, csv, ast, hashlib
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from rig import build, BASE
import mujoco as mj
import numpy as np
from scene_setup import draw_setup
from score import audit
from batch_optical import sources

ROOT = Path(__file__).resolve().parent
def load(path):
    return json.loads(path.read_text())

def verify_boundary():
    # A small regression guard, not a sandbox. The sensor driver and the plant
    # are reviewed separately. They require the engine to create the readings.
    blocked = {'xpos','xmat','qpos','qvel','geom','contact','thread','angle',
               'site_xpos','site_xmat','eq_active','body','pose','d','m','stage'}
    for name in ['policy','observe','flow']:
        tree = ast.parse((ROOT/(name+'.py')).read_text())
        for x in ast.walk(tree):
            if isinstance(x,ast.Attribute):
                assert x.attr not in blocked, (name,x.lineno,x.attr)
            if isinstance(x,ast.ImportFrom):
                assert x.module in {'dataclasses','scipy.ndimage','optics_config','observe','policy','vision','scene_setup'}
            if isinstance(x,ast.Import):
                assert all(y.name=='numpy' for y in x.names)
    frozen = load(BASE/'holdout/retry/schedule.json')
    for k,h in frozen['sources'].items():
        assert hashlib.sha256((BASE/k).read_bytes()).hexdigest()==h, k

def contacts(m,q):
    d = mj.MjData(m)
    labels = [m.body(i).name for i in m.geom_bodyid]
    counts = Counter()
    for state in q:
        d.qpos[:] = state
        mj.mj_fwdPosition(m,d)
        types = set()
        for ct in d.contact:
            if ct.dist>=0:
                continue
            i,j = ct.geom
            x,y = labels[i],labels[j]
            arms = {x.split('_')[0],y.split('_')[0]}
            if arms=={'supply','assembly'}:
                types.add('cross')
            if 'wheel' in arms and arms.intersection(('supply','assembly')) and '_grip_' not in x+y:
                types.add('wheel')
        counts.update(types)
    return len(q),counts['cross'],counts['wheel']

def check(folder):
    if not (folder/'result.json').exists():
        return dict(seed=folder.name,passed=False,stop='missing output')
    r = load(folder/'result.json')
    z = dict(np.load(folder/'states.npz'))
    m = build(draw_setup(r['seed']))
    frames,cross,wheel = contacts(m,z['qpos'])
    assert np.all(np.diff(z['time'])>0) and np.all(np.diff(z['step'])>=0)
    rows = r['observations']
    a = audit(m,rows,z['samples'])
    assert a==r['audit']
    obs = {v['name']:v for v in rows if 'offset_mm' in v}
    inds = [v for v in rows if 'turns' in v]
    settled = r.get('independent',{})
    bypass = sum('missing' in v for v in rows)
    okay = bool(r['passed'] and [v['step'] for v in r['steps']]==list(range(1,8))
                and settled.get('settled') and settled['disc_lift_mm']>250
                and settled['seated_xy_mm']<4.2 and settled['ring_entry_height_error_mm']<2
                and settled['tool_held_height_mm']>250 and a.get('probe_deg',0)>2.
                and a.get('turns',0)>=1. and abs(a['advance_mm']-1.25*a['turns'])<.45)
    return dict(seed=r['seed'],case=r['case'],passed=okay,steps=len(r['steps']),
                stop=r['stop'],time_s=r['sim_s'],missing=bypass,
                hover_mm=obs.get('hover',{}).get('offset_mm'),
                aligned_mm=obs.get('aligned',{}).get('offset_mm'),
                probe_deg=obs.get('probe',{}).get('probe_deg'),
                visual_turns=inds[-1]['turns'] if inds else None,
                audit_turns=a.get('turns'),
                visual_advance_mm=inds[-1]['advance_mm'] if inds else None,
                audit_advance_mm=a.get('advance_mm'),
                final_load_N=settled.get('load_N'),return_mm=settled.get('tool_home_mm'),
                frames=frames,cross_frames=cross,arm_wheel_frames=wheel)

def controls():
    for name in ['normal','offset','drop','opaque','free']:
        r = load(ROOT/'evidence'/('30_'+name)/'result.json')
        assert r['passed']==(name in ['normal','offset','drop'])
        values = r['observations']
        if name=='opaque':
            assert len(values)==3 and all('missing' in v for v in values)
        if name=='free':
            assert values[-1]['name']=='probe'
            assert abs(values[-1]['probe_deg'])<1 and values[-1]['tool_step_deg']>5
        if r['passed']:
            assert r['audit']['turns']>=1
            assert values[-1]['turns']>=1+3/360
    print('Boundary, original station and five local controls checked')

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('path',type=Path,nargs='?')
    ap.add_argument('--jobs',type=int,default=2)
    args=ap.parse_args()
    verify_boundary()
    controls()
    if not args.path:
        print(check(ROOT/'evidence'/'full_30_offset'))
    else:
        s=load(args.path/'schedule.json')
        local = sources()
        earlier = args.path/'frozen'/'policy.py'
        if earlier.exists():
            local['policy.py'] = hashlib.sha256(earlier.read_bytes()).hexdigest()
        assert local==s['sha256']
        with ProcessPoolExecutor(args.jobs) as pool:
            rows=list(pool.map(check,[args.path/str(seed) for seed in s['seeds']]))
        with (args.path/'summary.csv').open('w',newline='') as f:
            fields = list(dict.fromkeys(k for r in rows for k in r))
            w=csv.DictWriter(f,fields)
            w.writeheader()
            for row in rows:
                w.writerow({k:round(v,6) if isinstance(v,float) else v for k,v in row.items()})
        print('passes',sum(v['passed'] for v in rows),'/',len(rows))

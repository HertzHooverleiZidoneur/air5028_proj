"""Recompute physical acceptance and sampled collision checks for paired fresh runs."""
import os
import sys
from pathlib import Path
import json
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'lab/servo'),str(ROOT/'lab')]
from verify_optical import check
from batch_optical import sources


def main():
    roots=[Path(p) for p in sys.argv[1:]]
    if not roots:raise SystemExit('Usage: python tools/audit_visual_runs.py RUN_ROOT [...]')
    for root in roots:
        manifest=json.loads((root/'manifest.json').read_text())
        assert manifest['sha256']==sources(), 'Sources/assets differ from run manifest'
        results=json.loads((root/'results.json').read_text())
        expected={(s,c,k) for s in manifest['seeds'] for c in manifest['cases'] for k in ('legacy','workshop')}
        assert {(r['seed'],r['case'],r['style']) for r in results}==expected
        assert all(r['passed'] for r in results)
        audited=[]
        for r in results:
            os.environ['BIKE_APPEARANCE']=r['style']
            folder=root/f"{r['style']}-{r['seed']}-{r['case']}"
            value=check(folder)
            value['style']=r['style']
            assert value['passed'] and value['cross_frames']==0 and value['arm_wheel_frames']==0, folder
            if r['case']=='drop':assert value['missing']==2,folder
            audited.append(value)
            print(folder.name,'verified',flush=True)
        (root/'trajectory-audit.json').write_text(json.dumps(audited,indent=2,default=float))

if __name__=='__main__':main()

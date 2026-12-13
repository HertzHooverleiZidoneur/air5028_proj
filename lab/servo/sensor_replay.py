"""Recompute actuator decisions on a machine that has no MuJoCo installation."""
from pathlib import Path
import sys, json
import numpy as np
from policy import servo

def run(folder):
    inputs = iter(json.loads((folder/'inputs.json').read_text()))
    frames = np.load(folder/'images.npz',allow_pickle=False)
    commands = []
    measurements = []
    def image(key,name):
        kind,k,n,idx=next(inputs)
        assert (kind,k,n)==('image',key,name)
        return frames['rgb'+idx],frames['depth'+idx]
    def sensor(kind):
        def get(side):
            t,s,value=next(inputs)
            assert (t,s)==(kind,side)
            return [np.array(x) for x in value]
        return get
    def emit(kind):
        def write(*cmd):
            commands.append([kind,*cmd])
        return write
    def log(name,**record):
        measurements.append((name,record))
    servo(image,sensor('fk'),sensor('pads'),emit('grip'),emit('move'),emit('wait'),log)
    assert next(inputs,None) is None
    assert 'mujoco' not in sys.modules
    # Open the reference sequence only after the policy returns.
    expected = json.loads((folder/'commands.json').read_text())
    assert len(commands)==len(expected)
    for cmd,ref in zip(commands,expected,strict=True):
        for x,y in zip(cmd,ref,strict=True):
            if isinstance(y,str):
                assert x==y
            else:
                np.testing.assert_allclose(x,y,rtol=0,atol=1e-10)
    result = dict(frames=len(frames.files)//2,outputs=len(commands),
                  move=sum(c[0]=='move' for c in commands),grip=sum(c[0]=='grip' for c in commands),
                  wait=sum(c[0]=='wait' for c in commands),
                  turns=measurements[-1][1]['turns'],advance_mm=measurements[-1][1]['advance_mm'],
                  all_match=True,mujoco_imported='mujoco' in sys.modules)
    print(json.dumps(result,indent=2))

if __name__=='__main__':
    run(Path(sys.argv[1]))

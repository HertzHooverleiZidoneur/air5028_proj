"""Record all inputs and command outputs of one S5/S6 interval, in separate files."""
import argparse, json
from pathlib import Path
from unittest.mock import patch
import numpy as np
from full import Station
from experiment import plain
import flow
import policy

def collect(out):
    inputs,outputs,views = [],[],{}
    def record(image,fk,pads,grip,move,wait,log):
        def camera(key,name):
            rgb,dep = image(key,name)
            ident = str(len(views)//2)
            views['rgb'+ident] = rgb
            views['depth'+ident] = dep
            inputs.append(['image',key,name,ident])
            return rgb,dep
        def get(tag,fn):
            def measure(s):
                result = fn(s)
                inputs.append([tag,s,result])
                return result
            return measure
        def send(tag,fn):
            def apply(*args):
                outputs.append([tag,*args])
                fn(*args)
            return apply
        policy.servo(camera,get('fk',fk),get('pads',pads),send('grip',grip),
                     send('move',move),send('wait',wait),log)
        for name,values in [('inputs',inputs),('commands',outputs)]:
            (out/(name+'.json')).write_text(json.dumps(values,default=plain))
        np.savez_compressed(out/'images.npz',**views)
        print(len(views)//2,'images,',len(outputs),'commands')

    with patch.object(flow,'servo',record):
        Station(out/'run',40,'drop').execute()

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('folder',type=Path)
    a=ap.parse_args()
    a.folder.mkdir(parents=True,exist_ok=False)
    collect(a.folder)

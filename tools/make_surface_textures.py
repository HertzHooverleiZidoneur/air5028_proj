"""Deterministic, locally authored albedo textures; no external asset downloads."""
from pathlib import Path
import numpy as np
from PIL import Image

OUT = Path(__file__).resolve().parents[1] / 'lab/assets/surfaces'

def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(5028)
    y, x = np.mgrid[0:512, 0:512] / 512
    # Periodic low-contrast grain avoids conspicuous tile boundaries.
    grain = (np.sin(2*np.pi*(x*24 + .3*np.sin(2*np.pi*y))) +
             .3*np.sin(2*np.pi*x*97 + .2*np.sin(4*np.pi*y)))
    wood = np.array([187,151,107]) + grain[...,None]*np.array([9,8,6])
    noise = rng.normal(0, 1.1, (512,512,1))
    brushed = 231 + 5*np.sin(2*np.pi*x*137) + 2*np.sin(2*np.pi*x*53)
    rubber = 213 + rng.normal(0, 5, (512,512)) + 2*np.sin(2*np.pi*x*90)
    paint = 235 + rng.normal(0, 1.5, (512,512))
    for name, a in [('oak',wood+noise),('brushed',brushed),('rubber',rubber),('paint',paint)]:
        if a.ndim==2: a=np.repeat(a[...,None],3,axis=2)
        Image.fromarray(np.clip(a,0,255).astype('uint8')).save(OUT/(name+'.png'))

if __name__=='__main__': main()

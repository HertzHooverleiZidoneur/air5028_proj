"""Pose playback of one archived AIR5058 experiment. No physics steps or controllers."""
from pathlib import Path
import json
import numpy as np
import mujoco as mj
from rig import build
from appearance import enhanced
from scene_setup import draw_setup

HERE = Path(__file__).resolve().parent
DEFAULT_RUN = HERE / 'evidence/full_30_offset'
STAGES = ('Ready', 'Handoff disc', 'Seat disc', 'Place lockring', 'Handoff tool',
          'Align socket', 'Turn ring', 'Return tool')

class Recording:
    def __init__(self, folder=DEFAULT_RUN):
        self.folder = Path(folder)
        self.record = json.loads((self.folder/'result.json').read_text())
        with np.load(self.folder/'states.npz', allow_pickle=False) as z:
            self.times = z['time'].copy()
            self.q = z['qpos'].copy()
            self.stage = z['step'].astype(int)
            self.checkpoints = z['checkpoints'].copy()
        self.seed = self.record['seed']
        self.model = build(draw_setup(self.seed))
        if self.q.shape != (len(self.times), self.model.nq) or not np.all(np.diff(self.times)>0):
            raise ValueError('The recording and compiled model do not match')
        if self.checkpoints.shape != (7, self.model.nq):
            raise ValueError('Choose a completed seven-step run from full.py')
        self.q[-1] = self.checkpoints[-1]
        self.times[-1] = self.record['sim_s']
        self.duration = float(self.times[-1])
        self.landmarks = [0.] + [float(self.times[np.flatnonzero(self.stage==i)[0]]) for i in range(1,8)]
        self.measurements = [x for x in self.record['observations'] if 'offset_mm' in x]
        self.deltas = np.empty((len(self.q)-1,self.model.nv))
        for i,v in enumerate(self.deltas):
            mj.mj_differentiatePos(self.model,v,1.,self.q[i],self.q[i+1])
        # Better home framing in a free camera. These fields only affect the view.
        self.model.stat.center[:] = [-.01,-.035,.26]
        self.model.stat.extent = 1.31
        self.model.vis.global_.azimuth = 75.
        self.model.vis.global_.elevation = -25.
        if not enhanced():
            self.model.vis.headlight.diffuse[:] = [.38,.38,.38]

    def index(self,t):
        return max(0,int(self.times.searchsorted(t,side='right'))-1)

    def sample(self, data, t):
        t = min(self.duration,max(0.,float(t)))
        i = self.index(t)
        data.qpos[:] = self.q[i]
        if i < len(self.deltas) and t > self.times[i]:
            fraction = (t-self.times[i])/(self.times[i+1]-self.times[i])
            mj.mj_integratePos(self.model,data.qpos,self.deltas[i],fraction)
        data.time = t
        data.qvel[:] = 0.
        mj.mj_forward(self.model,data)
        return int(self.stage[i])

    def check(self):
        d = mj.MjData(self.model)
        max_err = 0.
        for i,t in enumerate(self.times):
            self.sample(d,t)
            max_err = max(max_err, float(np.max(np.abs(d.qpos-self.q[i]))))
            if not np.isfinite(d.xpos).all():
                raise ValueError('Invalid playback')
        assert max_err<1e-10
        assert self.model.cam_bodyid[self.model.camera('wrist').id] == self.model.body('assembly_grip_base').id
        assert all(self.sample(d,t)==i for i,t in enumerate(self.landmarks))
        self.sample(d,self.duration)
        print(f'MuJoCo {mj.__version__} | {len(self.q)} frames | {self.duration:.3f}s | '
              f'max saved-frame error {max_err:.2g} | {self.model.nq} positions | '
              f'final tool {d.body("tool").xpos.round(5)}', flush=True)

if __name__ == '__main__':
    Recording().check()

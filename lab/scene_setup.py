"""The environment supplies the seed. Nothing here is passed to the visual estimator."""
from dataclasses import dataclass, asdict
import numpy as np

@dataclass(frozen=True)
class Setup:
    seed: int
    rotor_dx: float
    rotor_dy: float
    ring_dx: float
    ring_dy: float
    tool_yaw: float
    dropout_s: float
    finger_limit_s: float
    def record(self):
        return asdict(self)

def draw_setup(seed):
    gen=np.random.default_rng(seed)
    return Setup(seed,*gen.uniform(-.020,.020,2),*gen.uniform(-.012,.012,2),
                 float(np.deg2rad(gen.uniform(-12,12))),
                 float(gen.uniform(.4,.8)) if gen.random()<.65 else 0.,
                 float(gen.uniform(.63,.81)) if gen.random()<.55 else 0.)

# External mount parameters and intrinsic calibration shared by the renderer and the estimator.
W,H=1536,768
ORIGIN=np.array([-.077,-.247,.76])
FOV_Y=35.0
FL=.5*H/np.tan(np.deg2rad(FOV_Y*.5))

SIDE_EYE=np.array([-.055,-.733,.695])
LOOK=np.array([-.055,-.130,.308])-SIDE_EYE
LOOK/=np.linalg.norm(LOOK)
RIGHT=np.array([1.,0.,0.])
UP=np.cross(RIGHT,LOOK)
SIDE_AXES=np.vstack([RIGHT,UP,LOOK])

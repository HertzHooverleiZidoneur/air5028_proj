"""Measured camera calibration and nominal fiducial layout in metres."""
import numpy as np

N = 448
# Fixed eye over the hub for pre-approach, plus a wrist-mounted eye.
CAMERAS = {'wrist': ((0.,0.,0.), 90.),
           'closeup': ((.119, .084, .88), 10.0),
           'bay': ((.332,-.255,.825), 47.),
           'wide': ((.119,.084,.88), 19.)}
# The first colour establishes the positive x direction on each part.
# Use three additional regularly spaced dots to fit the tool's 3D plane.
PAIR = {'ring': ('rose', 'lemon', .0176, .00824),
        'hub': ('red', 'aqua', .0070, .08324)}
DOTS = dict(rose=(1,0,1), lemon=(1,1,0), red=(1,0,0),
            aqua=(0,1,1), lime=(0,1,0), blue=(0,0,1))
TOOL = np.array([[.0267*np.cos(i*np.pi/2),.0267*np.sin(i*np.pi/2),.03024]
                 for i in range(4)])

# Wrist optical frame mounted beside the tilted Robotiq fingers.
a = np.deg2rad(38)
WRIST_R = np.array([[np.cos(a),0.,-np.sin(a)],[0.,-1.,0.],[-np.sin(a),0.,-np.cos(a)]])
WRIST_P = WRIST_R @ np.array([.068,0.,.052])
def extrinsic(key, fk):
    if key == 'wrist':
        p,r = fk
        return p+r@WRIST_P, r@WRIST_R
    return np.asarray(CAMERAS[key][0]), np.eye(3)

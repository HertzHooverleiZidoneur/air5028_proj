"""Consistent overview and one close camera per task phase."""
import numpy as np
from station import HUB

OVERVIEW=([-.89,-2.73,1.048],[-.021,-.035,.297],18.25)

def detail(studio,stage,t):
    d=studio.d
    rotor=d.body('rotor').xpos
    tool=d.body('tool')
    handle=tool.xpos-tool.xmat.reshape(3,3)[:,0]*.089
    ring=d.body('ring').xpos
    if stage==0:
        target=np.array([-.08,-.181,.064])
        eye=target+[.14,-.81,.66]
        fov=23
    elif stage==1:
        target=rotor+[.0,0.,.041]
        eye=target+[-.085,-.46,.269]
        fov=24
    elif stage==2:
        target=rotor+[0.,0.,.013]
        eye=target+[.055,-.45,.26]
        fov=22.
    elif stage==3:
        target=ring+[0.,0.,.014]
        eye=target+[-.066,-.36,.20]
        fov=22
    elif stage==4:
        target=handle+[0,0,.05]
        eye=target+[-.035,-.51,.257]
        fov=24.
    elif stage==5:
        target=tool.xpos+[0,0,.019]
        eye=target+[.088,-.39,.154]
        fov=19
    elif stage==6:
        target=HUB+[0.,0.,.083]
        eye=target+[.095,-.46,.50]
        fov=26
    else:
        target=handle+[0,0,.031]
        eye=target+[.01,-.53,.34]
        fov=23
    return (eye,target,fov)

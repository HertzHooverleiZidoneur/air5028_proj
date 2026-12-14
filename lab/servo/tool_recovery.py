"""Sensor-only recovery policy for a flat tool dropped onto the worktop.

Only RGB-D fitted poses, robot FK, pad loads and motion commands cross this
boundary. Fault timing and simulator object states are deliberately unavailable.
"""
from dataclasses import dataclass
import numpy as np
from observe import Blind
from policy import Halt


class GripLoss(Exception):
    """Raised by the pad monitor, never by the fault injector."""


@dataclass
class RecoveryResult:
    status: str
    holder: str
    position: list | None
    attempts: int
    reason: str = ''


def down(angle):
    y = np.array([np.cos(angle), np.sin(angle), 0.])
    z = np.array([0., 0., -1.])
    return np.column_stack((np.cross(y, z), y, z))


def locate_stable(io):
    previous = None
    stable = 0
    for i in range(18):
        try:
            tool = io.look('search')
            if previous is not None and np.linalg.norm(tool.p-previous.p) < .0018 and np.linalg.norm(tool.r-previous.r) < .045:
                stable += 1
            else:
                stable = 0
            previous = tool
            if stable >= 3:
                return tool
        except Blind:
            previous = None
            stable = 0
            io.event('OBSERVATION_MISSING', action='wait for a fresh frame, not proof of a drop')
        io.wait(.20)
    raise Halt('UNRECOVERABLE: tool not visible and stationary within search timeout')


def recover(io, expected, enabled=True, max_attempts=2):
    """Hold/retreat, confirm actual loss, reacquire, test-lift; return to caller.

    Scope is a flat, visible tool on the table in the supply-side bay. Tilt,
    workspace and approach screening reject unsafe grasps rather than pretending
    arbitrary dropped poses are supported.
    """
    io.event('SUSPECTED_LOSS', expected_position=expected.p.tolist())
    io.retreat()
    tool = locate_stable(io)
    displacement = float(np.linalg.norm(tool.p-expected.p))
    if displacement < .018:
        raise Halt('UNRECOVERABLE: ambiguous contact loss; tool has not visibly separated')
    io.event('DROP_CONFIRMED', position=tool.p.tolist(), separation_mm=displacement*1000)
    if not enabled:
        raise Halt('UNRECOVERABLE: tool dropped; recovery disabled for control experiment')
    # Search is optical. These are calibrated fixture safety bounds, not a
    # returned hard-coded grasp position. Only table-level flat poses qualify.
    if not (.02 < tool.p[0] < .34 and -.43 < tool.p[1] < -.20 and -.008 < tool.p[2] < .055):
        raise Halt('UNRECOVERABLE: tool outside the table recovery bay')
    if abs(tool.r[2,2]) < .98:
        raise Halt('UNRECOVERABLE: unsupported tilted tool')
    for attempt in range(1, max_attempts+1):
        tool = locate_stable(io)
        if not (.02 < tool.p[0] < .34 and -.43 < tool.p[1] < -.20 and -.008 < tool.p[2] < .055) or abs(tool.r[2,2])<.98:
            raise Halt('UNRECOVERABLE: new pose is outside recovery bounds')
        io.event('REGRASP_PLANNING', attempt=attempt, position=tool.p.tolist())
        candidates = []
        for lever in ((-.180, -.190, -.110, -.095, -.150, -.161, -.135) if tool.r[2,2]<0 else (-.095,-.110,-.135,-.150,-.161)) :
            point = tool.p + tool.r @ [lever, 0., .022]
            if tool.r[2,2] < 0: point[2] += .005
            orient = down(tool.theta+np.pi/2) if tool.r[2,2]<0 else tool.r@down(np.pi/2)
            if io.feasible(point, orient):
                candidates.append((point, orient))
        if not candidates:
            raise Halt('UNRECOVERABLE: no reachable collision-screened handle grasp')
        point, orient = candidates[0]
        io.grasp(point, orient)
        if min(io.pads()) < .04:
            io.event('REGRASP_RETRY', reason='bilateral pad load missing', attempt=attempt)
            io.retreat()
            continue
        before = tool
        io.lift(.10)
        after = io.look('after_lift')
        residual = float(np.linalg.norm(after.p-before.p-[0.,0.,.10]))
        if min(io.pads()) > .04 and residual < .010 and after.p[2]-before.p[2] > .07:
            io.event('LIFT_VERIFIED', follow_error_mm=residual*1000)
            io.upright(tool)
            upright = io.look('after_test_lift')
            if upright.r[2,2]<.98 or min(io.pads())<.04:
                raise Halt('UNRECOVERABLE: lost tool during orientation recovery')
            io.event('RECOVERED', attempt=attempt, follow_error_mm=residual*1000, position=upright.p.tolist())
            return RecoveryResult('RECOVERED', 'supply', upright.p.tolist(), attempt)
        io.event('REGRASP_RETRY', reason='tool did not follow test lift', attempt=attempt)
        io.retreat()
    raise Halt('UNRECOVERABLE: regrasp attempts exhausted')

"""Sensor-policy unit tests; no simulator dependency."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'lab/servo'))
import unittest
from types import SimpleNamespace
import numpy as np
from observe import Part,Blind
from policy import Halt
from tool_recovery import recover,locate_stable
from drop_fault import ReleaseFault

class Tests(unittest.TestCase):
    def io(self, p=(.18,-.29,.03)):
        state=SimpleNamespace(position=np.array(p),events=[],grasped=False)
        def event(name,**kw):state.events.append(name)
        def lift(h):state.position=state.position+[0,0,h]
        def grasp(p,r):state.grasped=True
        io=SimpleNamespace(event=event,retreat=lambda:None,look=lambda label:Part(state.position.copy(),np.eye(3)),wait=lambda s:None,feasible=lambda p,r:True,grasp=grasp,pads=lambda:[1.,1.],lift=lift,upright=lambda t:None)
        return io,state
    def test_recover(self):
        io,s=self.io();r=recover(io,Part(np.array([.2,-.3,.15]),np.eye(3)))
        self.assertEqual(r.status,'RECOVERED');self.assertTrue(s.grasped)
        self.assertEqual(s.events[-1],'RECOVERED')
    def test_disabled(self):
        io,s=self.io()
        with self.assertRaisesRegex(Halt,'disabled'):recover(io,Part(np.array([.2,-.3,.15]),np.eye(3)),False)
        self.assertFalse(s.grasped)
    def test_outside(self):
        io,s=self.io((.5,-.3,.03))
        with self.assertRaisesRegex(Halt,'outside'):recover(io,Part(np.array([.2,-.3,.15]),np.eye(3)))
        self.assertFalse(s.grasped)
    def test_visual_missing_is_not_drop(self):
        io,s=self.io()
        def blind(label):raise Blind('occluded')
        io.look=blind
        with self.assertRaisesRegex(Halt,'timeout'):recover(io,Part(np.array([.2,-.3,.15]),np.eye(3)))
        self.assertNotIn('DROP_CONFIRMED',s.events)
    def test_no_path(self):
        io,s=self.io();io.feasible=lambda p,r:False
        with self.assertRaisesRegex(Halt,'collision-screened'):recover(io,Part(np.array([.2,-.3,.15]),np.eye(3)))
        self.assertFalse(s.grasped)
    def test_retry_limit(self):
        io,s=self.io();io.pads=lambda:[0.,0.]
        with self.assertRaisesRegex(Halt,'exhausted'):recover(io,Part(np.array([.2,-.3,.15]),np.eye(3)))
        self.assertEqual(s.events.count('REGRASP_RETRY'),2)
    def test_fault_only_commands_gripper(self):
        f=ReleaseFault(30,delay=.5);ctrl=np.array([7.,255.,9.])
        f.update(0,'monitored tool transport',ctrl,1)
        f.update(.49,'anything',ctrl,1);self.assertEqual(ctrl[1],255)
        f.update(.5,'anything',ctrl,1);np.testing.assert_array_equal(ctrl,[7,0,9])
        f.update(1.23,'anything',ctrl,1);np.testing.assert_array_equal(ctrl,[7,255,9])
        self.assertTrue(f.finished)

if __name__=='__main__':unittest.main()

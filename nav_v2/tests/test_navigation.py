import unittest
import numpy as np
from nav_v2.grid import Grid
from nav_v2.planner import line_ok,plan
from nav_v2.decision import Navigator
from nav_v2.sim import run

class TestNav(unittest.TestCase):
    def test_no_corner_cut(self):
        self.assertFalse(line_ok((0,0),(1,1),{(0,0),(1,1)}))
    def test_unobserved_not_free(self):
        g=Grid(.1,.2)
        g.observe({(0,0)},set(),0)
        self.assertEqual(g.snapshot(0)[0],set())
    def test_replan(self):
        g=Grid(.1,.1)
        g.observe({(x,y) for x in range(-5,21) for y in range(-8,9)},set(),0)
        n=Navigator((1.5,.05),g)
        pts=np.empty((0,2))
        initial=n.step((.05,.05),0,pts,0)
        self.assertEqual(initial["state"],"TRACK")
        g.observe(set(),{(6,y) for y in range(-4,5)},1)
        second=n.step((.05,.05),0,pts,1)
        self.assertEqual(second["state"],"TRACK")
        self.assertNotEqual(initial["path"],second["path"])
    def test_hold_and_dropout(self):
        n=Navigator((0,0))
        p=np.empty((0,2))
        self.assertEqual(n.step((0,0),0,p,0)["state"],"HOLD_GOAL")
        self.assertEqual(n.step((0,0),0,p,.8,False)["state"],"WAIT_DATA")
        self.assertEqual(n.step((0,0),0,p,1.1)["state"],"HOLD_GOAL")
        self.assertEqual(n.step((0,0),0,p,2.2)["state"],"ARRIVED")
    def test_known_occupied(self):
        self.assertEqual(plan((0,0),(1,1),{(0,0)},{(1,1)},{(0,0)})[0],"GOAL_OCCUPIED")
    def test_three_boxes(self):
        r=run("three")
        self.assertEqual(r["state"],"ARRIVED",r)
        self.assertLess(r["error"],.15)

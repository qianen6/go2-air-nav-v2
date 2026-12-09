import math
import tempfile
import unittest
from pathlib import Path
import numpy as np
from nav_v2.alignment import Align, local
from nav_v2.recording import Recorder,read_events
from nav_v2.replay import replay

def pose(t,**kw):
    return dict(dict(t=t,kind="pose",frame="odom",xyz=[0,0,0],xyzw=[0,0,0,1]),**kw)
def cloud(t,**kw):
    return dict(dict(t=t,kind="cloud",frame="odom",points=np.array([[1,.5,.3],[1,-.5,.3]]),source_time=12),**kw)
class TestData(unittest.TestCase):
    def test_frame_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"data"
            with Recorder(path) as recorder:
                for e in (pose(0),cloud(.1),cloud(.15),dict(kind="tick",t=.8)):
                    recorder.write(e)
            np.testing.assert_array_equal(list(read_events(path))[1]["points"],cloud(.1)["points"])
            r=list(replay(path))
            self.assertEqual(r,list(replay(path)))
            self.assertEqual([x["state"] for x in r],["READY","READY","WAIT_CLOUD"])
    def test_axes(self):
        a=Align()
        a.push(pose(0,xyzw=[0,0,math.sqrt(.5),math.sqrt(.5)]))
        a.push(cloud(.1))
        a.push(pose(.2,xyz=[-1,2,0]))
        np.testing.assert_allclose(a.push(cloud(.21))["pose_xy"],[2,1])
        np.testing.assert_allclose(local([[-1,2]],[0,0],math.pi/2),[[2,1]])
    def test_pose_stale(self):
        a=Align()
        a.push(pose(0))
        self.assertEqual(a.push(cloud(.25))["state"],"WAIT_POSE")
    def test_invalid_clears_old_pose(self):
        a=Align()
        a.push(pose(0))
        self.assertEqual(a.push(pose(.01,frame="world"))["state"],"INVALID_POSE")
        self.assertEqual(a.push(cloud(.02))["state"],"WAIT_POSE")
        self.assertEqual(a.push(pose(.03,xyzw=[0,0,0,0]))["state"],"INVALID_POSE")
    def test_cloud_rejected(self):
        a=Align()
        a.push(pose(0))
        for e in (cloud(.1,frame="world"),cloud(.15,points=np.array([[np.nan,0,0]]))):
            self.assertEqual(a.push(e)["state"],"INVALID_CLOUD")
        self.assertEqual(a.status(.16),"WAIT_CLOUD")
    def test_no_cloud(self):
        self.assertEqual(Align().status(100),"WAIT_CLOUD")
if __name__=="__main__":
    unittest.main()

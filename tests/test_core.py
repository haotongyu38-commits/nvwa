import unittest
import numpy as np
from nvwa_common.geometry import cuboid_corners,intersect_three_planes,kabsch
from nvwa_common.tower import TowerRegistry,TowerObservation
from nvwa_common.interrupt import Checkpoint,InterruptManager

class TestGeometry(unittest.TestCase):
    def test_cuboid(self):
        c=cuboid_corners(.35)
        self.assertEqual(c.shape,(8,3))
        self.assertTrue(np.all(c[:4,2]==0))
        self.assertTrue(np.all(c[4:,2]==.35))
    def test_intersections(self):
        p=intersect_three_planes([[1,0,0,-1],[0,1,0,-2],[0,0,1,-3]])
        self.assertTrue(np.allclose(p,[1,2,3]))
        self.assertIsNone(intersect_three_planes([[1,0,0,-1],[1,0,0,-2],[0,1,0,-3]]))
    def test_kabsch(self):
        c=cuboid_corners(.35)
        R=np.array([[0,-1,0],[1,0,0],[0,0,1]])
        result,t=kabsch(c,c@R.T+[2,3,4])
        self.assertTrue(np.allclose(result,R))
        self.assertTrue(np.allclose(t,[2,3,4]))

class TestState(unittest.TestCase):
    def test_tower_debounce(self):
        reg=TowerRegistry()
        reg.finish(TowerObservation(1,1,("red","top"),"RED",1))
        outputs=[reg.observe(TowerObservation(1,t,("red","top"),"BLUE",1)) for t in (2,3,4)]
        self.assertEqual([bool(o) for o in outputs],[False,False,True])
    def test_interrupt(self):
        m=InterruptManager()
        m.start(Checkpoint("navigate",6,1))
        self.assertTrue(m.event("e1",2))
        self.assertFalse(m.event("e1",2))
        self.assertEqual(m.mode,"CANCEL_PENDING")
        m.cancelled_and_stopped()
        self.assertEqual(m.task.target_id,2)
        m.repair_verified(5)
        self.assertEqual(m.mode,"RUNNING")
        self.assertEqual(m.task.target_id,6)
        self.assertEqual(m.task.world_version,5)

if __name__=="__main__":unittest.main()

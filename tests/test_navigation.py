import unittest
import numpy as np
from nvwa_common.localization import solve_se2_from_points,map_to_odom
from nvwa_common.topology import shortest_route

class TestNavigation(unittest.TestCase):
    def test_se2_map_local(self):
        local=np.array([[0,0],[2,0],[0,1],[1,1]],float)
        rot=np.array([[0,-1],[1,0]],float)
        world=local@rot.T+[4,5]
        T,rmse=solve_se2_from_points(local,world)
        self.assertTrue(np.allclose(T[:2,:2],rot))
        self.assertTrue(np.allclose(T[:2,2],[4,5]))
        self.assertLess(rmse,1e-9)
    def test_insufficient_anchor(self):
        with self.assertRaises(ValueError):solve_se2_from_points([[0,0]],[[1,1]])
    def test_map_odom(self):
        A=np.eye(4);B=np.eye(4)
        A[0,3]=3;B[0,3]=1
        self.assertAlmostEqual(map_to_odom(A,B)[0,3],2)
    def test_route(self):
        edges=[{"from":"start","to":"ramp","cost":2,"allowed":True},
               {"from":"ramp","to":"tower","cost":3,"allowed":True},
               {"from":"start","to":"tower","cost":1,"allowed":False}]
        path,cost=shortest_route(edges,"start","tower")
        self.assertEqual(path,["start","ramp","tower"])
        self.assertEqual(cost,5)
if __name__=="__main__":unittest.main()

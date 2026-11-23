import unittest
import numpy as np
from nvwa_common.geometry import cuboid_corners
from nvwa_common.placement import projected_footprint,convex_polygon_covers_points
from nvwa_common.ball import fit_ball_center
from nvwa_common.field_features import signed_plane_distance,observability
from nvwa_common.tower import TowerRegistry,TowerObservation

class TestAdvanced(unittest.TestCase):
    def test_cuboid_inside_green(self):
        cuboid=cuboid_corners(.35);T=np.eye(4)
        T[:2,3]=[.5,.5]
        outline=projected_footprint(cuboid,T)
        green=[[0,0],[1,0],[1,1],[0,1]]
        self.assertTrue(convex_polygon_covers_points(green,outline,.02))
        T[0,3]=.95
        self.assertFalse(convex_polygon_covers_points(green,projected_footprint(cuboid,T)))
    def test_ball_radius_known(self):
        theta=np.linspace(0,np.pi,25);phi=np.linspace(0,2*np.pi,30)
        center=np.array([.4,-.2,1.4])
        cloud=np.array([center+.105*np.array([np.sin(t)*np.cos(a),np.sin(t)*np.sin(a),np.cos(t)]) for t in theta for a in phi])
        estimated,metrics=fit_ball_center(cloud,.105)
        self.assertLess(np.linalg.norm(estimated-center),.001)
        self.assertTrue(metrics["valid"])
    def test_observability(self):
        self.assertEqual(observability([[1,0,0,0,0,0]],6)["rank"],1)
        self.assertAlmostEqual(signed_plane_distance([0,0,3],[0,0,1,-1]),2.)
    def test_one_event_until_recovered(self):
        reg=TowerRegistry(required_frames=2)
        reg.finish(TowerObservation(1,0,("red","top"),"RED",1))
        first=reg.observe(TowerObservation(1,1,("red","top"),"BLUE",1))
        second=reg.observe(TowerObservation(1,2,("red","top"),"BLUE",1))
        third=reg.observe(TowerObservation(1,3,("red","top"),"BLUE",1))
        self.assertIsNone(first)
        self.assertEqual(second["type"],"TOP_FLIPPED")
        self.assertIsNone(third)
        reg.observe(TowerObservation(1,4,("red","top"),"RED",1))
        self.assertIsNone(reg.observe(TowerObservation(1,5,("red","top"),"BLUE",1)))
        self.assertIsNotNone(reg.observe(TowerObservation(1,6,("red","top"),"BLUE",1)))
if __name__=="__main__":unittest.main()

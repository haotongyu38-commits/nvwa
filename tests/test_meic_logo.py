import unittest
import numpy as np
import cv2
from nvwa_common.meic_logo_pose import estimate_logo_pose

class TestMeicLogo(unittest.TestCase):
    def test_oblique_logo(self):
        w=.20;h=.12
        xyz=np.array([[-w/2,-h/2,0],[w/2,-h/2,0],[w/2,h/2,0],[-w/2,h/2,0]],float)
        K=np.array([[700,0,640],[0,700,360],[0,0,1]],float)
        rotation=np.array([.8,.25,.1],float)
        translation=np.array([.02,-.03,.60],float)
        projected=cv2.projectPoints(xyz,rotation,translation,K,np.zeros(5))[0].reshape(4,2)
        result=estimate_logo_pose(projected,K,np.zeros(5),w,h,ambiguity_px=.01)
        self.assertEqual(result["status"],"VALID")
        self.assertTrue(np.allclose(result["tvec"],translation,atol=1e-4))
    def test_invalid_size(self):
        with self.assertRaises(ValueError):
            estimate_logo_pose(np.zeros((4,2)),np.eye(3),np.zeros(5),0,1)
if __name__=="__main__":unittest.main()

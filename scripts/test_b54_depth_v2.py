import unittest
import numpy as np
from b54_depth_v2 import planes, towers, preview

class OrganizedDepth(unittest.TestCase):
    k = np.array([[600.,0,320],[0,600.,300],[0,0,1]])
    up = [0,-1,0]
    def scene(self, clipped=False):
        z=np.zeros((600,640),np.float32)
        z[190:600 if clipped else 610,215:425]=1.
        # for full tower move base upper edge to y=140, lower to y=560
        if not clipped:
            z[:]=0;z[140:560,215:425]=1.
            z[39:211,264:376]=0 # reset only above contact, restore base below
            z[140:560,215:425]=1.
            z[39:151,264:376]=1.075
        else:
            z[65:177,264:376]=1.075
        return z
    def test_full_stack(self):
        z=self.scene(); r=planes(z,self.k,None,self.up,3); g=towers(r,self.up)
        self.assertTrue(any(t['layers']==3 for t in g),(r,g))
        self.assertEqual(preview(z,r,g).shape,(600,640,3))
    def test_holes(self):
        z=np.zeros((600,640),np.float32);z[90:510,215:425]=1.;z[300:303,:]=0
        r=planes(z,self.k,None,self.up,3)
        self.assertTrue(any(p['hypothesis']=='TWO_BASE_HYPOTHESIS' for p in r),r)
    def test_wide_negative(self):
        z=np.zeros((600,640),np.float32);z[195:405,110:530]=1.
        r=planes(z,self.k,None,self.up,3)
        self.assertTrue(any(p['hypothesis']=='REJECTED_REGION' for p in r),r)
        self.assertEqual(towers(r,self.up),[])
    def test_partial(self):
        z=np.zeros((600,640),np.float32);z[310:,215:425]=1.
        r=planes(z,self.k,None,self.up,3)
        self.assertTrue(any(p['hypothesis']=='PARTIAL_TWO_BASE' for p in r),r)
    def test_floor(self):
        y,x=np.mgrid[0:600,0:640]; z=np.zeros((600,640),np.float32)
        valid=y>380;z[valid]=.35*600/(y[valid]-300)
        self.assertEqual(planes(z,self.k,None,self.up,3),[])

if __name__=='__main__': unittest.main()

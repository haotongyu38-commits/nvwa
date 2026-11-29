import unittest
import numpy as np
from b54_depth_core import depth_quality, structure, vertical_planes


class DepthBaseline(unittest.TestCase):
    def test_sizes(self):
        self.assertEqual(structure(.35, .689), 'TWO_BASE_HYPOTHESIS')
        self.assertEqual(structure(.20, .196), 'TOP_SIZE_ONLY')
        self.assertEqual(structure(.70, .35), 'UNKNOWN')
        self.assertEqual(structure(.35, .35, True), 'PARTIAL')

    def test_quality(self):
        q = depth_quality(np.array([[0., np.nan], [.25, 1.]]))
        self.assertEqual(q['valid_fraction'], .5)
        self.assertEqual(q['usable_fraction'], .25)

    def test_planes(self):
        k = np.array([[600., 0, 320], [0, 600., 300], [0, 0, 1]])
        for width, height, expected in [(.35,.70,'TWO_BASE_HYPOTHESIS'),
                                        (.20,.20,'TOP_SIZE_ONLY'),
                                        (.70,.35,'UNKNOWN')]:
            z = np.zeros((600,640), np.float32)
            z[300-int(height*300):300+int(height*300),
              320-int(width*300):320+int(width*300)] = 1.
            r = vertical_planes(z,k,None,[0,-1,0],stride=3)
            self.assertTrue(any(p['hypothesis']==expected for p in r),r)
        self.assertEqual(vertical_planes(np.zeros((600,640)),k,None,[0,-1,0]), [])


if __name__ == '__main__':
    unittest.main()

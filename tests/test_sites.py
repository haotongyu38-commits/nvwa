import unittest
from nvwa_common.site_frames import parse_sites
class TestSites(unittest.TestCase):
    def test_missing(self):
        self.assertEqual(parse_sites({"tower_sites":[]}),[])
    def test_eight(self):
        entries=[{"id":i,"xyz_m":[i,0,0],"yaw_rad":0} for i in range(1,9)]
        self.assertEqual(len(parse_sites({"tower_sites":entries})),8)
    def test_duplicate(self):
        entries=[{"id":1,"xyz_m":[i,0,0]} for i in range(8)]
        with self.assertRaises(ValueError):parse_sites({"tower_sites":entries})
    def test_incomplete(self):
        with self.assertRaises(ValueError):parse_sites({"tower_sites":[{"id":1,"xyz_m":[0,0,0]}]})
if __name__=="__main__":unittest.main()

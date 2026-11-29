"""Startup-only regression; never called by the camera launcher."""
import copy
import tempfile
import unittest
from pathlib import Path
import yaml
from b54_bringup_config import read

class BringupConfig(unittest.TestCase):
    def setUp(self):
        path=Path(__file__).resolve().parents[1]/"configs/bringup/b54_camera.yaml"
        self.cfg=yaml.safe_load(path.read_text(encoding="utf-8"))
    def parse(self, cfg):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"config.yaml"
            path.write_text(yaml.safe_dump(cfg),encoding="utf-8")
            return read(path)
    def test_team_goal(self):
        self.assertEqual(self.parse(self.cfg)["B53_TARGET_UP"],"BLUE_UP")
        other=copy.deepcopy(self.cfg);other["team_color"]="red"
        self.assertEqual(self.parse(other)["B53_TARGET_UP"],"RED_UP")
    def test_flip_config(self):
        self.assertEqual(self.parse(self.cfg)["B54_FLIP_BASE_FRAME"],"base_link")
        other=copy.deepcopy(self.cfg);other["geometry"].update(flip_base_frame="br/base_link",flip_preferred_axis="y")
        self.assertEqual(self.parse(other)["B54_FLIP_PREFERRED_AXIS"],"y")
        other["geometry"]["flip_preferred_axis"]="z"
        with self.assertRaises(ValueError):self.parse(other)
    def test_invalid(self):
        for key,value in [("team_color","green"),("target_tower",9),("mode","unknown"),("ros_domain_id",True)]:
            with self.subTest(key=key):
                bad=copy.deepcopy(self.cfg);bad[key]=value
                with self.assertRaises(ValueError):self.parse(bad)
    def test_config_transport(self):
        cfg=copy.deepcopy(self.cfg);cfg["transport"]="dds";cfg["models"]["pose_confidence"]=.42
        result=self.parse(cfg)
        self.assertEqual(result["B53_TRANSPORT"],"dds")
        self.assertEqual(result["B53_POSE_CONFIDENCE"],"0.42")
        self.assertEqual(result["B53_COLOR_PROFILE"],"1280x720x30")

if __name__=="__main__": unittest.main()

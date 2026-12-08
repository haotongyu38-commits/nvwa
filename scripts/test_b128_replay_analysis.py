import tempfile
import unittest
from pathlib import Path
from b128_replay_analysis import analyze,bin_for

class ReportTests(unittest.TestCase):
    def test_separate_populations_and_missing(self):
        def row(name,**v):return {"name":name,"values":v}
        frames=[{"frame_id":0,"stamp_ns":123,"wall_ms":25.0,"status":[
            row("b54/trace/geometry",geometry_ms="15",monotonic_ns="123",pose_ok="true"),
            row("b53/frame",primary_geometry_ms="8"),
            row("b53/instance/0",size_audit_median_z_m="2.4",inferred="false",cad_edge_mm="--",geom_fail_reason="NO_QUAD"),
            row("b54/inferred_display/1",size_audit_median_z_m="2.4",inferred="true",cad_edge_mm="200",geom_fail_reason="NO_QUAD"),
            row("b54/trace/geometry_audit",geom_fail_reason="NO_QUAD")]}]
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);report=analyze(iter(frames),p)
            self.assertEqual(report["distance_bins"]["2-2.5"]["ordinary"],1)
            self.assertEqual(report["distance_bins"]["2-2.5"]["inferred"],1)
            self.assertEqual(report["distance_bins"]["2-2.5"]["noninferred_cad"],0)
            self.assertEqual(report["geometry_audit_separate"]["NO_QUAD"],1)
            self.assertEqual(report["priorities"][0]["ordinary_rows"],1)
            self.assertNotIn("roi_stage_ms",report["timing_ms"])
            self.assertEqual(report["timing_ms"]["geometry_ms"]["slowest"][0]["frame_id"],0)
            self.assertTrue((p/"instance_diagnostics.csv").exists())
            self.assertTrue((p/"bottlenecks.md").exists())
        self.assertEqual(bin_for("--"),"unknown")
if __name__=="__main__":unittest.main()

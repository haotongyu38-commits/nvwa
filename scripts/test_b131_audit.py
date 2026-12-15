#!/usr/bin/env python3
import csv
import gzip
import tempfile
import unittest
from pathlib import Path

from b131_audit import audit, bucket, GEOM, TRACE
from b54_debug_capture import Log


class AuditTests(unittest.TestCase):
    def test_live_window(self):
        from types import SimpleNamespace as S
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"session.jsonl.gz"
            log = Log(path, {"b131_events": True})
            values = dict(sequence="78", b131_parent="0", b131_crop_pass="true", b131_result="MATERIAL")
            msg = S(header=S(stamp=S(sec=1, nanosec=2), frame_id="rgb"),
                    status=[S(name="b53/frame", level=0, message="",
                              values=[S(key=k, value=v) for k, v in values.items()])])
            log.record(TRACE, msg)
            log.report_window()
            log.report_window()
            log.close("test")
            lines = (path.parent/"live.log").read_text().splitlines()
            self.assertIn("seq=78 frames=1 targets=1 crops=1", lines[0])
            self.assertIn("MATERIAL", lines[0])
            self.assertIn("frames=0", lines[1])

    def test_pair_shadow(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            log = Log(root/"session_test.jsonl.gz", {"start_unix_ns": 1, "b131_events": True})
            for seq, result in enumerate(("PAIR_NO_UNIQUE_MATCH", "PAIR_HOLDOUT", "SHADOW_PAIR_SUPPORTED"), 1):
                values = dict(sequence=str(seq), b131_parent="-1", b131_proposal="CROP_SEG_PAIR" if seq==3 else "RAW_SEG_PAIR",
                              b131_crop_pass="true", b131_children="PAIR_DET_SEG" if seq>1 else "NO_PAIR",
                              b131_result=result)
                log.emit(dict(kind="diag", topic=TRACE, stamp_ns=seq*1000, rows=[
                    dict(name="b53/frame", values=list(values.items()), message=""),
                    dict(name=GEOM, values=[("sequence", str(seq))], message="")]))
            log.close("test")
            counts = audit(root, root/"report")["counts"]
            self.assertEqual([counts["pair_shadow_"+key] for key in
                              ("requests", "crops", "matched", "supported")], [3, 3, 2, 1])
            self.assertEqual((counts["crop_discovered_pairs"], counts["crop_discovered_verified"]), (1, 1))

    def test_pair_and_rotation(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            log = Log(root/"session_test.jsonl.gz", {"start_unix_ns": 1, "b131_events": True}, 1)
            for seq in range(6):
                def row(name, **data):
                    return dict(name=name, values=list(data.items()), message="MASK_COVERAGE")
                msg = dict(kind="diag", topic=TRACE, stamp_ns=seq*1000, rows=[
                    row("b53/frame", sequence=str(seq), b131_parent="0", b131_result="NO_LAYER_EVIDENCE",
                        b131_view="PAIR_SPANS", b131_band_step="true",
                        tower_display_count=str(seq%2), b131_pair_masks="2",
                        b131_filtered_wires="1", b131_overlap_retries="1", b131_overlap_recovered="0",
                        b131_component_masks="2", b131_red_pairs="1", b131_blue_pairs="1",
                        b131_seam_pairs="2", b131_seam_masks="1", b131_isolated_hidden="3",
                        b131_scan_count="3", b131_scan_drawn="1", b131_scan_ms="0.4",
                        b131_single_attempts="2", b131_single_ready="1", b131_single_drawn="1"),
                    row("b54/inferred_display/4", b131_band_step="true", b130_seam_result="CURRENT_PARTIAL"),
                    row(GEOM, sequence=str(seq), geometry_ms="3.0"),
                    row(GEOM+"_audit", index="0", seg_class="1", geom_fail_reason="OK",
                        geom_plane_measured="true", geom_cad_available="true", coast_applied="true"),
                    row(GEOM+"_audit", index="1", seg_class="1", geom_fail_reason="NO_QUAD",
                        geom_plane_measured="true", geom_cad_available="false", coast_applied="false"),
                    row("b53/instance/1", size_audit_median_z_m="2.3", far_mask_quad="MASK_IOU"),
                    row("b53/instance/0", size_audit_median_z_m="2.3", upper_evidence_level="L0",
                        far_mask_quad="MASK_IOU", far_mask_quad_iou="0.8840",
                        far_mask_350="SIDE_SUPPORT", far_mask_200="EDGE_LENGTH",
                        size_reject_reason="OVERSIZE_REGION"),
                    row("b53/instance/0", span_lattice_cell="0/2", size_audit_median_z_m="2.3"),
                    row("b54/b131_local/0", b131_local_roi="SEG_ONLY", b131_local_decode="DECODED",
                        b131_local_kpts="5", b131_local_z_m="2.72", b131_local_result="PREVIEW_QUEUED"),
                    dict(name="b54/roi_duplicate/5", message="B131_LOCAL_RGBD_DISPLAY_ONLY",
                         values=[("b131_local_roi", "SEG_ONLY"), ("b131_local_index", "0"),
                                 ("b130_pnp_face_evidence_for", "0"),
                                 ("geometry_use", "REJECTED_DISPLAY_ONLY")]),
                    dict(name="b54/roi_duplicate/6", message="B131_LOCAL_RGBD_DISPLAY_ONLY",
                         values=[("b130_pnp_conflict_row", "1")]),
                    dict(name="b54/inferred_display/7", message="B131_LOCAL_RGBD_DISPLAY_ONLY",
                         values=[("b131_local_roi", "DET_SEG"), ("upper_evidence_level", "L2"),
                                 ("b131_replaced_placeholders", "1")]),
                    row("b131/association", source="raw", index="0", pose="1", matched="-1"),
                    row("b54/inferred_display/0", b130_stack_source="B131_RAW_PARENT",
                        b130_stack_layer="1", upper_evidence_level="L2")])
                log.emit(msg)
                log.emit(msg)
                if seq < 5:
                    log.flush()
            log.close("test")
            (root/"latest.jsonl.gz").symlink_to(log.path)
            stats = audit(root, root/"report")
            self.assertEqual(stats["local_outcomes"], {"SEG_ONLY/FACE_UPDATE": 4,
                             "LEGACY/CONFLICT": 4, "DET_SEG/L2": 4})
            self.assertEqual(stats["local_roi_results"], {"SEG_ONLY/DECODED/PREVIEW_QUEUED": 4})
            with (root/"report/local.csv").open(encoding="utf-8-sig") as f:
                self.assertEqual([(r["b131_local_kpts"], r["range_m"], r["outcome"])
                                  for r in csv.DictReader(f)], [("5", "2.5-3", "FACE_UPDATE")]*4)
            self.assertEqual(stats["counts"]["b131_single_attempts"], 8)
            self.assertEqual(stats["counts"]["b131_scan_count"], 12)
            self.assertEqual(stats["counts"]["b131_pair_masks"], 8)
            self.assertEqual(stats["counts"]["b131_seam_pairs"], 8)
            self.assertEqual(stats["counts"]["b131_component_masks"], 8)
            self.assertEqual(stats["counts"]["b131_red_pairs"], 4)
            self.assertEqual(stats["counts"]["b131_blue_pairs"], 4)
            self.assertEqual(stats["counts"]["b131_seam_masks"], 4)
            self.assertEqual(stats["counts"]["b131_isolated_hidden"], 12)
            self.assertEqual(stats["counts"]["b131_filtered_wires"], 4)
            self.assertEqual(stats["counts"]["b131_overlap_recovered"], 0)
            self.assertEqual(stats["timing"]["b131_scan_ms"]["p95"], 0.4)
            for field in ("b131_scan_drawn", "b131_single_ready", "b131_single_drawn", "view_frames", "pair_spans_frames", "band_parent_frames",
                          "band_material_layers", "replaced_placeholders"):
                self.assertEqual(stats["counts"][field], 4)
            self.assertEqual(len(stats["files"]), 4)
            self.assertEqual(stats["counts"]["geometry_frames"], 4)
            self.assertEqual(stats["counts"]["duplicate_frames"], 4)
            self.assertEqual(stats["counts"]["cad_coast"], 4)
            self.assertEqual(stats["counts"]["cad_without_coast"], 0)
            self.assertEqual(stats["association"]["raw/MASK_COVERAGE"], 4)
            self.assertEqual(stats["layer_levels"]["L2"], 4)
            self.assertEqual(stats["class_range_m"]["1/2-2.5"]["candidates"], 8)
            self.assertEqual(stats["class_range_m"]["1/2-2.5"]["post_plane_no_cad"], 4)
            self.assertNotIn("OK", stats["class_range_failures"]["1/2-2.5"])
            self.assertEqual(stats["class_range_failures"]["1/2-2.5"]["NO_QUAD"], 4)
            self.assertEqual(stats["class_range_details"]["1/2-2.5"]["far_mask_quad"]["MASK_IOU"], 4)
            with (root/"report/parents.csv").open(encoding="utf-8-sig") as f:
                parent_rows = list(csv.DictReader(f))
                self.assertEqual(len(parent_rows), 8)
                self.assertEqual(parent_rows[0]["far_mask_quad_iou"], "0.8840")
            self.assertEqual(audit(root, start=4)["counts"]["geometry_frames"], 2)
            self.assertTrue(audit(root, start=8)["errors"])
            self.assertEqual(bucket("2.5"), "2.5-3")
            self.assertEqual(bucket("nan"), "unknown")
            with gzip.open(root/"broken.jsonl.gz", "wb") as f:
                f.write(b'{"b53/frame": "b54/trace/geometry"')
            self.assertTrue(audit(root)["errors"])


if __name__ == "__main__":
    unittest.main()

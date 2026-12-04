#!/usr/bin/env python3
"""Regression fixtures only: not physical measurements."""
import json
import tempfile
import unittest
from pathlib import Path
from b123_shadow_stats import REQUIRED, load, summarize

def row(seq, **fields):
    return {"instance":"b123/shadow/instance/0","sequence":str(seq),
            **dict.fromkeys(REQUIRED,"--"),"b123_pnp_valid":"false",
            "b123_pnp_points_used":"0","queue_status":"PROCESSED",**fields}

def frame(seq, status="PROCESSED", count="1"):
    return {"sequence":str(seq),"queue_status":status,"raw_seg_count":count,"stamp_ns":str(seq*33333333)}

class AuditStatsTests(unittest.TestCase):
    def test_old_timing_and_all_skipped(self):
        good=row(1,b123_pnp_solve_ms="4.0")
        skip=row(2,b123_pnp_solve_ms="0.0",queue_status="SHADOW_QUEUE_FULL")
        frames={"1":frame(1),"2":frame(2,"SHADOW_QUEUE_FULL")}
        x=summarize(frames,[good,skip])
        self.assertEqual(x["solve_ms"],{"n":1,"p50":4.0,"p95":4.0,"max":4.0})
        self.assertEqual(x["queue_status"]["SHADOW_QUEUE_FULL"],1)
        self.assertEqual(x["valid_instance_rate"]["denominator"],2)
        y=summarize({"2":frames["2"]},[skip])
        self.assertEqual(y["solve_ms"]["n"],0)
        self.assertIsNone(y["solve_ms"]["p50"])

    def test_shared_reference_and_valid_ambiguity(self):
        fields=dict(b123_pnp_valid="true",b123_pnp_ambiguous="true",
                    b123_pnp_reject_reason="AMBIGUOUS",b123_pnp_points_used="6",
                    b123_nominal_mm="350",b123_legacy_edge_mm="350",
                    b123_pnp_yaw_rms_px="1,1,1,1",b123_pnp_yaw_index="2",
                    b123_pnp_vs_plane_angle_deg="20",b123_pnp_reproj_median_px="1.2",
                    b123_pnp_reproj_max_px="9",b123_pnp_worst_point_index="6",
                    b123_pnp_worst_point_px="9",b123_pnp_worst_point_conf=".9")
        shared=row(1,**fields,b123_legacy_kpt_dependency="SHARED_OR_POSSIBLY_SHARED",
                   b123_center_delta_mm="1")
        clean=row(2,**fields,b123_legacy_kpt_dependency="NO_KEYPOINT_REFINEMENT",
                  b123_center_delta_mm="15",b123_depth_seed_independent="true",b123_depth_seed_delta_mm="20")
        mixed=row(3,**fields,b123_legacy_kpt_dependency="SHARED_OR_POSSIBLY_SHARED",
                  b123_center_delta_mm="2",b123_depth_seed_independent="true",b123_depth_seed_delta_mm="30")
        x=summarize({str(i):frame(i) for i in (1,2,3)},[shared,clean,mixed])
        self.assertEqual(x["no_keypoint_refinement_legacy_center_delta_mm"]["n"],1)
        self.assertEqual(x["no_keypoint_refinement_legacy_center_delta_mm"]["p50"],15)
        self.assertEqual(x["shared_or_possible_legacy_center_delta_mm"]["n"],2)
        self.assertEqual(x["independent_depth_seed_center_delta_mm"]["n"],2)
        self.assertEqual(x["ambiguous_rate_among_solved"]["rate"],1)
        self.assertEqual(x["yaw_gap_percent"]["p95"],0)
        self.assertEqual(x["worst_point_gt6px_index_counts"],{"6":3})
        self.assertEqual(x["plane_angle_gt14_8"]["count"],3)
        self.assertEqual(x["by_points"]["6"]["reproj_median_px"]["p50"],1.2)

    def test_zero_reason_three_point_and_coverage(self):
        low=row(1,b123_kpt_final_count="0",b123_kpt_zero_reason="LOW_CONF")
        missed=row(2,b123_kpt_final_count="0",b123_kpt_zero_reason="ROI_MISS")
        skipped=row(3,b123_kpt_final_count="6",queue_status="SHADOW_QUEUE_FULL")
        invalid=row(4,b123_pnp_valid="true",b123_pnp_points_used="3")
        frames={str(i):frame(i,"SHADOW_QUEUE_FULL" if i==3 else "PROCESSED") for i in range(1,6)}
        x=summarize(frames,[low,missed,skipped,invalid])
        self.assertEqual(x["points_used_zero_reasons"],{"LOW_CONF":1,"ROI_MISS":1,"NOT_EVALUATED_SHADOW_QUEUE_FULL":1})
        self.assertEqual(x["valid_below_four_excluded"],1)
        self.assertEqual(x["valid_instance_rate"],{"n":0,"denominator":5,"rate":0.0})
        self.assertEqual(x["missing_instance_rows"],1)

    def test_duplicate_and_equal_bbox_sampling(self):
        fr=frame(1,count="2")
        r0=row(1)
        r1={**r0,"instance":"b123/shadow/instance/1"}
        a={"sequence":"1","bbox":"8,8,56,56","depth_sampling_actual":"79","reject_reason":"POINTS_LOW"}
        b={**a,"depth_sampling_actual":"80","reject_reason":"CAD_AVAILABLE"}
        records=[("b123/shadow/frame",fr),(r0["instance"],r0),(r1["instance"],r1),
                 ("b123/shadow/sampling/0",a),("b123/shadow/sampling/1",b)]
        event={"topic":"/br/diagnostics/b54_trace","rows":[{"name":n,"values":list(v.items())} for n,v in records]}
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"log.jsonl"
            p.write_text((json.dumps(event)+"\n")*2)
            frames,rows,dup,sampling=load(str(p))
        x=summarize(frames,rows,dup,sampling)
        self.assertEqual(x["duplicate_rows_removed"],2)
        self.assertEqual(x["sampling_rows"],2)
        self.assertEqual(x["sampling_points_low"]["depth_sampling_actual"]["p50"],79)
        self.assertEqual(x["missing_instance_rows"],0)

if __name__=="__main__":
    unittest.main()

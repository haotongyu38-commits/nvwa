#!/usr/bin/env python3
"""Dependency-free replay harness unit fixtures (no ROS or hardware)."""
import json
import unittest
from types import SimpleNamespace as NS
from b128_replay import valid_triplet, interval, distance_bin, summarize, pack_trace, diagnostic_level

def header(t, frame="wrist_optical"):
    sec, nano=divmod(t,10**9)
    return NS(stamp=NS(sec=sec,nanosec=nano),frame_id=frame)

def image(t, enc, width=16,height=8):
    step=width*(3 if enc=="rgb8" else 2)
    return NS(header=header(t),encoding=enc,width=width,height=height,
              is_bigendian=False,step=step,data=bytes(step*height))

def info(t):
    return NS(header=header(t),width=16,height=8,k=[10.,0.,8.,0.,10.,4.,0.,0.,1.])

class ReplayTests(unittest.TestCase):
    def test_triplets(self):
        t=10**10
        rgb=image(t,"rgb8")
        depth=image(t+8_000_000,"16UC1")
        self.assertTrue(valid_triplet(rgb,depth,info(t),12_000_000))
        self.assertFalse(valid_triplet(rgb,depth,info(t-8_000_000),12_000_000))
        depth.header.frame_id="wrong"
        self.assertFalse(valid_triplet(rgb,depth,info(t),12_000_000))
        depth.header.frame_id=rgb.header.frame_id
        depth.data=b""
        self.assertFalse(valid_triplet(rgb,depth,info(t),12_000_000))
    def test_cadence(self):
        self.assertEqual(interval(10),100_000_000)
        self.assertEqual(interval(30),30_000_000)
    def test_diagnostic_byte_json(self):
        for severity in range(4):
            for level in (bytes([severity]), bytearray([severity]), severity):
                row = NS(name="b53/frame", message="DIAGNOSTIC_ONLY", level=level,
                         values=[NS(key="sequence", value="1")])
                encoded = json.dumps(pack_trace(NS(status=[row])))
                self.assertEqual(json.loads(encoded)[0]["level"], severity)
                self.assertEqual(json.loads(encoded)[0]["values"]["sequence"], "1")
        with self.assertRaises(ValueError):
            diagnostic_level(b"")
        with self.assertRaises(ValueError):
            diagnostic_level(b"ab")
        with self.assertRaises(ValueError):
            diagnostic_level(256)

    def test_summary(self):
        def row(name,**values):
            return {"name":name,"values":values}
        frame={"wall_ms":20.,"status":[
            row("b53/frame",b128_metric_rect_supported="1"),
            row("b54/trace/geometry",geometry_ms="9.5"),
            row("b53/instance/0",size_audit_median_z_m="2.5",inferred="false",cad_edge_mm="350"),
            row("b54/inferred_display/1",size_audit_median_z_m="2.5",inferred="true",cad_edge_mm="200",
                b128_metric_rect_preview="true",b128_metric_rect_reason="PREVIEW_SUPPORTED")]}
        r=summarize(iter([frame]))
        self.assertEqual(r["frames"],1)
        self.assertEqual(r["metric_preview_frames"],1)
        self.assertEqual(r["geometry_ms"]["p95"],9.5)
        b=r["distance_bins"]["2.5-3"]
        self.assertEqual(b["ordinary_rows"],1)
        self.assertEqual(b["noninferred_cad"],1)
        self.assertEqual(b["inferred_rows"],1)
        self.assertEqual(b["metric_preview"],1)
        self.assertEqual(distance_bin("--"),"unknown")

if __name__=="__main__":
    unittest.main()

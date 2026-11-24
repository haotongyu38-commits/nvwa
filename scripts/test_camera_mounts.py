#!/usr/bin/env python3
"""Synthetic regression only; no real accuracy claim."""
import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calibrate_camera_mounts import inverse, solve, transform


def pose(x=0., y=0., z=0., yaw=0.):
    t = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    t[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    t[:3, 3] = [x, y, z]
    return t


def fixture():
    result = {"units": "m", "transform_convention": "T_destination_source",
              "acceptance": {"max_translation_error_m": .005,
                             "max_rotation_error_deg": 1., "max_skew_ns": 20_000_000},
              "cameras": []}
    expected = []
    for idx, parent in enumerate(("base_link", "wrist_link")):
        mount = pose(.2, -.04, .3, .4 + idx)
        expected.append(mount)
        rows = []
        for i in range(11):
            base_parent = np.eye(4) if idx == 0 else pose(.3, .01*i, .5, i*.2)
            board = pose(1., .1*i, .2, .1*i)
            camera_board = inverse(base_parent @ mount) @ board
            stamp = 1_000_000_000 + i*100_000_000
            rows.append({"image_stamp_ns": stamp, "board_stamp_ns": stamp+100,
                         "parent_stamp_ns": stamp+50, "T_base_board": board.tolist(),
                         "T_base_parent": base_parent.tolist(),
                         "T_camera_board": camera_board.tolist()})
        result["cameras"].append({"serial": str(idx), "measurement_source": "SYNTHETIC",
                                  "mount": "fixed" if idx == 0 else "moving_wrist",
                                  "parent_frame": parent, "camera_frame": f"cam{idx}_optical_frame",
                                  "fit_samples": rows[:8], "validation_samples": rows[8:]})
    return result, expected


class CalibrationTests(unittest.TestCase):
    def test_both_mounts(self):
        data, expected = fixture()
        result = solve(data)
        self.assertTrue(result["validation_passed"])
        self.assertFalse(result["tf_publication_authorized"])
        for c, t in zip(result["cameras"], expected):
            np.testing.assert_allclose(c["T_parent_camera"], t, atol=1e-10)

    def test_outlier(self):
        data, _ = fixture()
        data["cameras"][0]["fit_samples"][0]["T_base_board"][0][3] += .2
        result = solve(data)
        self.assertTrue(result["validation_passed"])
        self.assertNotIn(0, result["cameras"][0]["fit_inliers"])

    def test_validation_failure(self):
        data, _ = fixture()
        data["cameras"][1]["validation_samples"][0]["T_base_board"][0][3] += .03
        self.assertFalse(solve(data)["validation_passed"])

    def test_timing_and_duplicate(self):
        data, _ = fixture()
        row = data["cameras"][1]["fit_samples"][0]
        row["parent_stamp_ns"] += 100_000_000
        with self.assertRaises(ValueError):
            solve(data)
        data, _ = fixture()
        data["cameras"][0]["validation_samples"][0] = data["cameras"][0]["fit_samples"][0]
        with self.assertRaises(ValueError):
            solve(data)

    def test_bad_rotation_and_wrist_parent(self):
        t = np.eye(4)
        t[0, 0] = -1
        with self.assertRaises(ValueError):
            transform(t)
        data, _ = fixture()
        data["cameras"][1]["parent_frame"] = "base_link"
        with self.assertRaises(ValueError):
            solve(data)


if __name__ == "__main__":
    unittest.main()

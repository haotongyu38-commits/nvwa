#!/usr/bin/env python3
"""Offline mount calibration from measured paired board poses; never publishes TF."""
import argparse
import json
import math
from pathlib import Path

import numpy as np


def transform(value):
    t = np.asarray(value, dtype=float)
    if t.shape != (4, 4) or not np.isfinite(t).all():
        raise ValueError("Expected finite 4x4 transform")
    r = t[:3, :3]
    if (not np.allclose(t[3], [0, 0, 0, 1], atol=1e-9, rtol=0)
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-6, rtol=0)
            or abs(np.linalg.det(r) - 1) > 1e-6):
        raise ValueError("Not a proper rigid transform")
    return t


def inverse(t):
    out = np.eye(4)
    out[:3, :3] = t[:3, :3].T
    out[:3, 3] = -out[:3, :3] @ t[:3, 3]
    return out


def residual(a, b):
    delta = inverse(a) @ b
    angle = math.acos(float(np.clip((np.trace(delta[:3, :3])-1)/2, -1, 1)))
    return float(np.linalg.norm(delta[:3, 3])), math.degrees(angle)


def mean_pose(poses):
    out = np.eye(4)
    out[:3, 3] = np.mean([p[:3, 3] for p in poses], axis=0)
    u, _, vt = np.linalg.svd(np.sum([p[:3, :3] for p in poses], axis=0))
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(u @ vt)
    out[:3, :3] = u @ correction @ vt
    return out


def candidate(row, parent, max_skew_ns):
    # Every pose is T_destination_source, acting on column coordinates.
    stamps = [row["image_stamp_ns"], row["board_stamp_ns"]]
    if parent != "base_link":
        stamps.append(row["parent_stamp_ns"])
    if any(type(s) is not int or s <= 0 for s in stamps):
        raise ValueError("Positive integer acquisition timestamps required")
    if max(stamps) - min(stamps) > max_skew_ns:
        raise ValueError("Unsynchronized board/robot/image")
    base_board = transform(row["T_base_board"])
    camera_board = transform(row["T_camera_board"])
    base_parent = np.eye(4) if parent == "base_link" else transform(row["T_base_parent"])
    return inverse(base_parent) @ base_board @ inverse(camera_board)


def solve_camera(spec, limits):
    parent, child = spec["parent_frame"], spec["camera_frame"]
    if not isinstance(parent, str) or not isinstance(child, str) or not parent or not child or parent == child:
        raise ValueError("Distinct parent and optical camera frames required")
    if not child.endswith("_optical_frame"):
        raise ValueError("Camera frame must be optical")
    if spec["mount"] not in ("fixed", "moving_wrist"):
        raise ValueError("Unknown mount")
    if (spec["mount"] == "fixed") != (parent == "base_link"):
        raise ValueError("Fixed mounts use base_link; moving mounts use actual wrist parent")
    for key in ("serial", "measurement_source"):
        if not isinstance(spec[key], str) or not spec[key].strip():
            raise ValueError("Missing measured provenance: " + key)
    translation = float(limits["max_translation_error_m"])
    angle = float(limits["max_rotation_error_deg"])
    skew = limits["max_skew_ns"]
    if (not math.isfinite(translation) or not 0 < translation <= .1
            or not math.isfinite(angle) or not 0 < angle <= 10
            or type(skew) is not int or not 0 <= skew <= 50_000_000):
        raise ValueError("Explicit bounded acceptance limits required")
    train, holdout = spec["fit_samples"], spec["validation_samples"]
    if not 6 <= len(train) <= 200 or not 3 <= len(holdout) <= 200:
        raise ValueError("Need >=6 fit and >=3 independent validation samples")
    stamps = [s["image_stamp_ns"] for s in train + holdout]
    if len(set(stamps)) != len(stamps):
        raise ValueError("Duplicate/reused acquisition")
    fit = [candidate(row, parent, skew) for row in train]
    check = [candidate(row, parent, skew) for row in holdout]

    def inliers(t):
        return [i for i, p in enumerate(fit)
                if (lambda e: e[0] <= translation and e[1] <= angle)(residual(t, p))]
    # Robust medoid initialization, then chordal SO(3) average on consensus.
    seed = max(fit, key=lambda p: len(inliers(p)))
    ids = inliers(seed)
    if len(ids) < max(6, math.ceil(.8 * len(fit))):
        raise ValueError("No stable mount consensus")
    pose = mean_pose([fit[i] for i in ids])
    ids = inliers(pose)
    if len(ids) < max(6, math.ceil(.8 * len(fit))):
        raise ValueError("Mount refinement lost consensus")
    pose = mean_pose([fit[i] for i in ids])
    # Validate on separate physical observations; never remove validation failures.
    errors = [residual(pose, p) for p in check]
    passed = (all(i in inliers(pose) for i in ids)
              and all(t <= translation and a <= angle for t, a in errors))
    return {
        "parent_frame": parent, "camera_frame": child, "serial": spec["serial"],
        "mount": spec["mount"], "measurement_source": spec["measurement_source"],
        "T_parent_camera": pose.tolist(),
        "fit_inliers": ids, "fit_count": len(fit),
        "validation_errors": [{"translation_m": t, "rotation_deg": a} for t, a in errors],
        "validation_passed": bool(passed),
        "tf_publication_authorized": False,
    }


def solve(data):
    if data.get("units") != "m" or data.get("transform_convention") != "T_destination_source":
        raise ValueError("Explicit metric units and transform convention required")
    cameras = data["cameras"]
    if not isinstance(cameras, list) or not 1 <= len(cameras) <= 8:
        raise ValueError("Expected 1..8 camera records")
    result = [solve_camera(c, data["acceptance"]) for c in cameras]
    if len({c["camera_frame"] for c in result}) != len(result):
        raise ValueError("Duplicate optical frame")
    if len({c["serial"] for c in result}) != len(result):
        raise ValueError("Duplicate camera serial")
    return {"schema": "nvwa_mount_calibration_v1", "units": "m",
            "validation_passed": all(c["validation_passed"] for c in result),
            "tf_publication_authorized": False, "cameras": result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        result = solve(json.loads(args.input.read_text()))
        # Do not overwrite measured calibration, even with a passing estimate.
        with args.output.open("x") as f:
            json.dump(result, f, indent=2, allow_nan=False)
            f.write("\n")
    except (OSError, KeyError, TypeError, ValueError, np.linalg.LinAlgError) as e:
        parser.exit(2, f"Calibration rejected: {e}\n")
    print("VALIDATION_PASS" if result["validation_passed"] else "VALIDATION_FAIL")
    return 0 if result["validation_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Validate explicit fixed IMU-to-D455 optical calibration; emit only a safe env value."""
import argparse
import math
from pathlib import Path
import re
import yaml

TOKEN = re.compile(r"[A-Za-z0-9_./:-]+")

def validate(data, directory):
    if data.get("verified") is not True or data.get("rigid_mount") is not True:
        raise ValueError("calibration not verified or mount is not rigid")
    if data.get("parent_frame") != "body":
        raise ValueError("parent must be Point-LIO IMU body, not lidar shell/base")
    def token(value):
        if not isinstance(value, str) or value.upper() == "UNKNOWN" or not TOKEN.fullmatch(value):
            raise ValueError("missing or malformed calibration identity")
        return value
    frame = token(data.get("optical_frame"))
    version = token(data.get("version"))
    if frame in ("body", "camera_init"):
        raise ValueError("optical frame must be the real camera header frame")
    identities = data.get("device_identity") or {}
    token(identities.get("mid360_serial"))
    token(identities.get("d455_serial"))
    report = data.get("source_report")
    if not isinstance(report, str) or report.upper() == "UNKNOWN" or not (directory / report).is_file():
        raise ValueError("real calibration report file required")
    def vec(value, n):
        if not isinstance(value, list) or len(value) != n or any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
            raise ValueError("invalid calibration vector")
        return [float(x) for x in value]
    t = vec(data.get("translation_m"), 3)
    q = vec(data.get("quaternion_xyzw"), 4)
    if abs(math.sqrt(sum(x*x for x in q))-1.) >= .01:
        raise ValueError("calibration quaternion is not unit length")
    return " ".join([frame, version] + [str(x) for x in t+q])

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("calibration", type=Path)
    a = p.parse_args()
    print(validate(yaml.safe_load(a.calibration.read_text()), a.calibration.resolve().parent))

if __name__ == "__main__":
    main()

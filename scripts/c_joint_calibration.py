#!/usr/bin/env python3
"""Validate a real, versioned rigid IMU-to-D455 calibration bundle.
Checks evidence consistency, not physical truth. No automatic L3 certification.
"""
import argparse, hashlib, json, math, re, subprocess
from pathlib import Path
import yaml

TOKEN = re.compile(r"[A-Za-z0-9_./:-]+")
def token(value):
    if not isinstance(value,str) or value.upper()=="UNKNOWN" or not TOKEN.fullmatch(value):
        raise ValueError("missing or malformed calibration identity")
    return value
def vec(value,n):
    if not isinstance(value,list) or len(value)!=n or any(type(x) not in (int,float) or not math.isfinite(x) for x in value):
        raise ValueError("invalid calibration vector")
    return [float(x) for x in value]
def hashed(directory,entry):
    if not isinstance(entry,dict) or not isinstance(entry.get("path"),str):raise ValueError("missing evidence path")
    p=directory/entry["path"]
    if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest()!=entry.get("sha256"):raise ValueError("evidence hash mismatch")
    return p
def validate(data,directory,identity=None):
    if data.get("verified") is not True or data.get("rigid_mount") is not True:raise ValueError("calibration not verified or mount is not rigid")
    if data.get("parent_frame")!="body":raise ValueError("parent must be Point-LIO IMU body")
    frame=token(data.get("optical_frame"));version=token(data.get("version"))
    if frame in ("body","camera_init","odom","map"):raise ValueError("invalid optical frame")
    ids=data.get("device_identity") or {}
    for k in ("mid360_serial","d455_serial"):token(ids.get(k))
    if identity is None or any(ids[k]!=identity.get(k) for k in ("mid360_serial","d455_serial")):raise ValueError("runtime device identity not confirmed/mismatch")
    report=json.loads(hashed(directory,data.get("source_report")).read_text())
    hashed(directory,data.get("identity_evidence"))
    hashed(directory,data.get("rigidity_evidence"))
    clock=json.loads(hashed(directory,data.get("time_sync_evidence")).read_text())
    if report.get("device_identity")!=ids or report.get("optical_frame")!=frame:raise ValueError("report device/frame mismatch")
    if report.get("measurement_method") not in ("independent_metrology","measured_rigid_landmarks"):raise ValueError("independent physical method required")
    source=Path(report.get("source_file",""))
    if not source.is_file() or hashlib.sha256(source.read_bytes()).hexdigest()!=report.get("source_sha256"):raise ValueError("correspondence source hash mismatch")
    # Recompute fit and holdout; never trust a claimed residual or fitted transform.
    from c_joint_calibrate import solve
    raw=yaml.safe_load(source.read_text())
    if raw.get("device_identity")!=ids or raw.get("optical_frame")!=frame or raw.get("measurement_method")!=report.get("measurement_method"):raise ValueError("source identity mismatch")
    result=solve(raw)
    t=vec(data.get("translation_m"),3);q=vec(data.get("quaternion_xyzw"),4)
    if abs(math.sqrt(sum(x*x for x in q))-1.)>=.01:raise ValueError("invalid quaternion")
    if max(abs(a-b) for a,b in zip(t,result["translation_m"]))>1e-6 or abs(abs(sum(a*b for a,b in zip(q,result["quaternion_xyzw"])))-1)>1e-5:raise ValueError("transform differs from independent solver")
    h=result["holdout"]
    if h["rms_m"]>.03 or h["p95_m"]>.05 or h["max_m"]>.08:raise ValueError("held-out residual exceeds provisional desk gate")
    if clock.get("device_identity")!=ids or clock.get("method")!="independent_timing_reference" or clock.get("verified") is not True:raise ValueError("independent clock evidence missing")
    for k,limit in [("offset_abs_ms",10),("jitter_p95_ms",10)]:
        v=clock.get(k)
        if type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=limit:raise ValueError("clock gate failed: "+k)
    return " ".join([frame,version]+[str(x) for x in t+q])
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("calibration",type=Path)
    p.add_argument("--identity",type=Path,required=True,help="current rig identity observation JSON, explicitly checked by operator")
    p.add_argument("--live",action="store_true",help="verify connected D455 serial via librealsense enumeration")
    a=p.parse_args()
    ids=json.loads(a.identity.read_text())
    if a.live:
        result=subprocess.run(["rs-enumerate-devices","-s"],capture_output=True,text=True,check=True,timeout=10)
        serial=token(ids.get("d455_serial"))
        if not any("D455" in line and re.search(r"(?<![A-Za-z0-9])"+re.escape(serial)+r"(?![A-Za-z0-9])",line) for line in result.stdout.splitlines()):
            raise ValueError("current D455 serial not found in librealsense enumeration; refuse calibrated fusion")
        # Vendor driver does not expose MID360 serial through a ROS identity message.
        # MID360 identity must be checked independently by operator against Viewer/export and profile IP.
    print(validate(yaml.safe_load(a.calibration.read_text()),a.calibration.resolve().parent,ids))
if __name__=="__main__":main()

#!/usr/bin/env python3
"""Future global-reference preflight. Does not certify GICP, publish TF or bind targets."""
import argparse,json,math,hashlib
from pathlib import Path
import yaml
from check_prior_map import check,sha256_of

class RegistrationIdentity:
    """Track changes in authoritative registration identity only, never grant pose validity."""
    def __init__(self):
        self.map_id=None;self.epoch=None;self.sequence=0;self.generation=0
    def update(self,map_id,epoch,sequence,expected_map_id,tf_source_stamp,observed_tf_stamp):
        if not expected_map_id or expected_map_id=="UNKNOWN" or map_id!=expected_map_id:
            self.invalidate();return "MAP_MISMATCH"
        if type(epoch) is not int or type(sequence) is not int or epoch<=0 or sequence<=0:
            self.invalidate();return "IDENTITY_UNKNOWN"
        if not tf_source_stamp or tf_source_stamp!=observed_tf_stamp:
            self.invalidate();return "TF_EVIDENCE_MISMATCH"
        if self.epoch==epoch and self.map_id==map_id and sequence<=self.sequence:
            self.invalidate();return "REPLAY_OR_ROLLBACK"
        changed=self.epoch!=epoch or self.map_id!=map_id
        self.map_id,self.epoch,self.sequence=map_id,epoch,sequence
        if changed:self.generation+=1
        return "NEW_GLOBAL_SESSION" if changed else "NEW_REGISTRATION_ATTEMPT"
    def invalidate(self):
        self.generation+=1
        # Keep last identity to prevent stale sequence from being accepted after an invalid attempt.

def field_sites(field,map_id):
    if not map_id or map_id=="UNKNOWN":return {"status":"UNKNOWN","sites":[]}
    if field.get("frame_id")!="map":return {"status":"INVALID","sites":[]}
    rows=field.get("tower_sites") or []
    if not rows:return {"status":"UNKNOWN","sites":[]}
    if len(rows)!=8 or {x.get("site_id") for x in rows}!=set(range(1,9)):return {"status":"INVALID","sites":[]}
    # A's field geometry is the only source of sites, no duplicate coordinate table.
    out=[]
    for x in rows:
        xy=x.get("xy");z=x.get("platform_height_m");sigma=x.get("position_std_m")
        if not isinstance(xy,list) or len(xy)!=2 or any(type(v) not in (int,float) or not math.isfinite(v) for v in xy):
            return {"status":"INVALID","sites":[]}
        if type(z) not in (int,float) or not math.isfinite(z) or type(sigma) not in (int,float) or not math.isfinite(sigma) or sigma<=0 or x.get("confirmed") is not True or not x.get("source") or x.get("map_id")!=map_id:
            return {"status":"UNKNOWN","sites":[]}
        out.append(dict(site_id=x["site_id"],xy=xy,platform_height_m=z,position_std_m=sigma,map_id=map_id,source=x["source"]))
    return {"status":"REVIEW_REQUIRED","sites":out}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--pcd",type=Path);p.add_argument("--purpose",choices=("lab","competition"),default="lab")
    p.add_argument("--field",type=Path,default=Path(__file__).resolve().parents[1]/"field/field_geometry.yaml")
    a=p.parse_args()
    map_id="UNKNOWN";reason="NO_PRIOR"
    if a.pcd:
        ok,reason,_=check(a.pcd,a.purpose)
        if ok:map_id=sha256_of(a.pcd)
    field=field_sites(yaml.safe_load(a.field.read_text()),map_id)
    print(json.dumps({"prior_map_id":map_id,"prior_check":reason,"field":field,"field_sha256":sha256_of(a.field),"global_pose_valid":False,"registration":"NOT_RUN","note":"preflight only; A evidence gate and verified camera_init-to-odom bridge required"},indent=2))
if __name__=="__main__":main()

"""Validate prior fixed tower-site positions; reject fake/unverified geometry."""
from __future__ import annotations
import math

def parse_sites(field):
    rows=field.get("tower_sites",[])
    if not rows:return []
    if len(rows)!=8:raise ValueError("Need all eight official tower sites")
    ids=set();result=[]
    for r in rows:
        id_=int(r["id"])
        pos=r["xyz_m"]; yaw=float(r.get("yaw_rad",0))
        if id_ not in range(1,9) or id_ in ids or len(pos)!=3:
            raise ValueError("site id or dimensions")
        xyz=tuple(float(x) for x in pos)
        if not all(math.isfinite(x) for x in (*xyz,yaw)):
            raise ValueError("non-finite position")
        ids.add(id_)
        result.append((id_,xyz,yaw))
    return result

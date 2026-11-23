#!/usr/bin/env python3
"""Generate Nav2 PGM + YAML from measured V3 field polygons.

Never invent field dimensions. Refuse incomplete templates.
Coordinates in meters; polygons are map XY, origin at map pixel lower-left.
"""
from pathlib import Path
import argparse
import cv2
import numpy as np
import yaml

def render_field(source):
    m=source
    res=m["resolution_m"]
    origin=m["origin_xy"]
    boundary=m["bounds_polygon"]
    if not res or res<=0 or origin is None or len(boundary)<3:
        raise ValueError("Missing official scaled field origin/boundary/resolution")
    world=np.asarray(boundary,float)
    if np.any(world[:,0]<origin[0]) or np.any(world[:,1]<origin[1]):
        raise ValueError("polygon outside origin")
    width=int(np.ceil((world[:,0].max()-origin[0])/res))+2
    height=int(np.ceil((world[:,1].max()-origin[1])/res))+2
    if width*height>50000000:
        raise ValueError("unreasonable map size")
    image=np.full((height,width),205,dtype=np.uint8)
    def px(poly):
        arr=np.asarray(poly,float)
        if arr.ndim!=2 or arr.shape[1]!=2 or len(arr)<3:
            raise ValueError("polygon must be Nx2")
        xx=np.rint((arr[:,0]-origin[0])/res).astype(np.int32)
        yy=height-1-np.rint((arr[:,1]-origin[1])/res).astype(np.int32)
        return np.stack([xx,yy],axis=1)
    cv2.fillPoly(image,[px(boundary)],254)
    for polygon in m.get("obstacle_polygons",[])+m.get("keepout_polygons",[]):
        cv2.fillPoly(image,[px(polygon)],0)
    yml={"image":"nvwa_field.pgm","mode":"trinary","resolution":float(res),
         "origin":[float(origin[0]),float(origin[1]),0.0],
         "negate":0,"occupied_thresh":0.65,"free_thresh":0.196}
    return image,yml

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--field",type=Path,required=True)
    parser.add_argument("--out",type=Path,required=True)
    args=parser.parse_args()
    source=yaml.safe_load(args.field.read_text())
    image,meta=render_field(source)
    args.out.mkdir(parents=True,exist_ok=True)
    if not cv2.imwrite(str(args.out/"nvwa_field.pgm"),image):
        raise RuntimeError("failed to write image")
    (args.out/"nvwa_field.yaml").write_text(yaml.safe_dump(meta,sort_keys=False))
if __name__=="__main__":main()

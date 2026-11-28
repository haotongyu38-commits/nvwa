#!/usr/bin/env python3
"""Offline generation only; no Python process in live TR/BR chain."""
import argparse
import csv
from pathlib import Path
import cv2
import numpy as np
STAGES=("IDLE","COLLECTING","CARRYING","AT_TRANSFER","PLACED","COMPLETED","FAULT","STONE_READY")
def main():
    p=argparse.ArgumentParser()
    p.add_argument("--out",default="optical_assets")
    p.add_argument("--size",type=int,default=240,help="black square pixel edge, multiple of 8")
    p.add_argument("--border",type=int,default=30)
    a=p.parse_args()
    if a.size<80 or a.size%8 or a.border<a.size//8: p.error("size multiple of 8; white border >= one module")
    out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    def make(id,name):
        if hasattr(cv2.aruco,"generateImageMarker"): m=cv2.aruco.generateImageMarker(d,id,a.size)
        else: m=cv2.aruco.drawMarker(d,id,a.size)
        im=cv2.copyMakeBorder(m,a.border,a.border,a.border,a.border,cv2.BORDER_CONSTANT,value=255)
        if not cv2.imwrite(str(out/name),im): raise RuntimeError(name)
    make(90,"fixed_090.png")
    with (out/"screen_assets.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow(["picture_index","tag_id","payload","filename"])
        inv=[(r,b,t) for r in range(4) for b in range(4-r) for t in range(4-r-b)]
        for s,stage in enumerate(STAGES):
            for i,(r,b,t) in enumerate(inv):
                for phase in range(2):
                    pic=2*(20*s+i)+phase;id=200+pic;name=f"pic_{pic:03d}.png"
                    make(id,name);w.writerow([pic,id,f"STATE={stage};RED={r};BLUE={b};TOP={t}",name])
        name="pic_320.png";im=np.full((a.size+2*a.border,)*2,255,np.uint8)
        if not cv2.imwrite(str(out/name),im):raise RuntimeError(name)
        w.writerow([320,-1,"UNKNOWN",name])
if __name__=="__main__":main()

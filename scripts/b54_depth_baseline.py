#!/usr/bin/env python3
"""Read-only B53 sqlite rosbag -> B54 independent depth baseline. No ROS nodes."""
import argparse
import bisect
import collections
import contextlib
import csv
import json
import pathlib
import re
import sqlite3
import time
import numpy as np
import cv2
import b54_depth_v2 as v2
from b54_depth_core import depth_quality, vertical_planes


def stamp(msg):
    return int(msg.header.stamp.sec)*10**9 + msg.header.stamp.nanosec


def messages(files, topic):
    for f in files:
        with contextlib.closing(sqlite3.connect(f.resolve().as_uri()+"?mode=ro", uri=True)) as db:
            yield from db.execute(
                "SELECT messages.timestamp,messages.data FROM messages JOIN topics "
                "ON messages.topic_id=topics.id WHERE topics.name=? ORDER BY messages.timestamp", (topic,))


def decode_depth(msg):
    enc = msg.encoding.upper()
    if enc not in ('16UC1', '32FC1'):
        raise ValueError("unsupported depth encoding "+enc)
    dtype = np.dtype(('>' if msg.is_bigendian else '<')+('u2' if enc=='16UC1' else 'f4'))
    if msg.step < msg.width*dtype.itemsize or len(msg.data) < msg.height*msg.step:
        raise ValueError("invalid image layout")
    raw = np.ndarray((msg.height,msg.width), dtype=dtype, buffer=bytes(msg.data),
                     strides=(msg.step,dtype.itemsize))
    return raw.astype(np.float32)*(0.001 if enc=='16UC1' else 1.)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('case', type=pathlib.Path)
    ap.add_argument('--out', type=pathlib.Path, required=True, help='new output directory')
    ap.add_argument('--depth-topic', default='/br/wrist/aligned_depth_to_color/image_raw')
    ap.add_argument('--info-topic', default='/br/wrist/color/camera_info')
    ap.add_argument('--every', type=int, default=5)
    ap.add_argument('--max-frames', type=int, default=120)
    ap.add_argument('--stride', type=int, default=6)
    ap.add_argument('--algorithm', choices=['v1','v2'], default='v2')
    ap.add_argument('--preview-every', type=int, default=10, help='save a marked depth PNG every N sampled frames; 0 disables')
    ap.add_argument('--roi', type=int, nargs=4, metavar=('X0','Y0','X1','Y1'))
    ap.add_argument('--distance-m', type=float, help='independently measured case distance')
    g=ap.add_mutually_exclusive_group()
    g.add_argument('--assume-level', action='store_true', help='lab only, explicitly uncalibrated optical -Y')
    g.add_argument('--up', type=float, nargs=3, help='measured up vector in aligned depth optical frame')
    a=ap.parse_args()
    if a.every<1 or a.max_frames<1 or a.preview_every<0 or not 2<=a.stride<=32:
        ap.error('invalid sampling parameters')
    root=a.case/'bag' if (a.case/'bag').is_dir() else a.case
    files=sorted(root.glob('*.db3'), key=lambda p:[int(x) if x.isdigit() else x for x in re.split(r'(\d+)',p.name)])
    if not files:
        ap.error('no SQLite rosbag .db3 files')
    if a.out.exists():
        ap.error('output directory already exists; not overwriting')
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image, CameraInfo
    up=[0,-1,0] if a.assume_level else a.up
    if up is not None and (not np.isfinite(up).all() or np.linalg.norm(up)<1e-8):
        ap.error('invalid up vector')
    infos=collections.defaultdict(dict)
    for _,raw in messages(files,a.info_topic):
        m=deserialize_message(raw,CameraInfo)
        if stamp(m)>0 and m.header.frame_id:
            infos[m.header.frame_id][stamp(m)]=m
    stamps={k:sorted(v) for k,v in infos.items()}
    a.out.mkdir(parents=True,exist_ok=False)
    counts=collections.Counter()
    frame_counts=collections.Counter()
    geometry_elapsed=[]
    if a.preview_every:
        (a.out/'previews').mkdir()
    fractions=[]
    roi_fractions=[]
    elapsed=[]
    n=0
    with (a.out/'frames.jsonl').open('w') as jf, (a.out/'frames.csv').open('w',newline='') as cf:
        cols=['stamp_ns','frame_id','width','height','valid_fraction','usable_fraction',
              'median_z_m','roi_valid_fraction','roi_usable_fraction','roi_median_z_m',
              'sync_ms','status','plane_count','size_candidate_count','tower_count','geometry_ms','elapsed_ms']
        writer=csv.DictWriter(cf,fieldnames=cols)
        writer.writeheader()
        for i,(_,raw) in enumerate(messages(files,a.depth_topic)):
            if i%a.every:
                continue
            if n>=a.max_frames:
                break
            start=time.perf_counter()
            m=deserialize_message(raw,Image)
            r=dict(stamp_ns=stamp(m),frame_id=m.header.frame_id,width=m.width,height=m.height,
                   status='NO_CALIBRATION',sync_ms=None,planes=[],towers=[],geometry_ms=None)
            z=decode_depth(m)
            roi=tuple(a.roi) if a.roi else None
            if roi and not (0<=roi[0]<roi[2]<=m.width and 0<=roi[1]<roi[3]<=m.height):
                raise ValueError('ROI outside image')
            r.update(depth_quality(z))
            if roi:
                r.update({'roi_'+k:v for k,v in depth_quality(z,roi).items()})
                roi_fractions.append(r['roi_valid_fraction'])
            ss=stamps.get(m.header.frame_id,[])
            j=bisect.bisect_left(ss,stamp(m))
            nearest=min(ss[max(0,j-1):j+1],key=lambda v:abs(v-stamp(m)),default=None)
            if stamp(m)>0 and nearest is not None:
                delta=nearest-stamp(m)
                r['sync_ms']=delta/1e6
                if abs(delta)<=12e6:
                    ci=infos[m.header.frame_id][nearest]
                    k=np.array(ci.k,dtype=float).reshape(3,3)
                    d=np.array(ci.d,dtype=float)
                    if (ci.width==m.width and ci.height==m.height and np.isfinite(k).all()
                            and k[0,0]>0 and k[1,1]>0 and np.isfinite(d).all()
                            and ci.distortion_model in ('plumb_bob','rational_polynomial','')
                            and len(d) in (0,4,5,8,12,14)
                            and (ci.distortion_model or not np.any(d))):
                        r['status']='QUALITY_ONLY_NO_UP' if up is None else 'GEOMETRY_CANDIDATES'
                        if up is not None:
                            gstart=time.perf_counter()
                            fn=v2.planes if a.algorithm=='v2' else vertical_planes
                            r['planes']=fn(z,k,d if d.size else None,up,a.stride,roi=roi)
                            if a.algorithm=='v2': r['towers']=v2.towers(r['planes'],up)
                            r['geometry_ms']=(time.perf_counter()-gstart)*1000
                            geometry_elapsed.append(r['geometry_ms'])
                    else:
                        r['status']='INVALID_CALIBRATION'
                else:
                    r['status']='SYNC_OUTSIDE_WINDOW'
            r['elapsed_ms']=(time.perf_counter()-start)*1000
            r['plane_count']=len(r['planes'])
            counts[r['status']]+=1
            accepted={'BASE_SIZE_ONLY','TOP_SIZE_ONLY','TWO_BASE_HYPOTHESIS','PARTIAL_BASE','PARTIAL_TWO_BASE'}
            r['size_candidate_count']=sum(p['hypothesis'] in accepted for p in r['planes'])
            r['tower_count']=len(r['towers'])
            kinds=set()
            for p in r['planes']:
                key='candidate_'+p['hypothesis']
                counts[key]+=1; kinds.add(key)
                if p.get('reject_reason'): counts['rejected_'+p['reject_reason']]+=1
            for t in r['towers']:
                key='tower_'+t['hypothesis']; counts[key]+=1; kinds.add(key)
            frame_counts.update(kinds)
            if r['size_candidate_count']: frame_counts['any_size_candidate']+=1
            if r['tower_count']: frame_counts['any_tower_candidate']+=1
            if a.preview_every and n%a.preview_every==0:
                img=v2.preview(z,r['planes'],r['towers'])
                if not cv2.imwrite(str(a.out/'previews'/f'{n:05d}_{r["stamp_ns"]}.png'),img):
                    raise OSError('preview write failed')
            fractions.append(r['valid_fraction'])
            elapsed.append(r['elapsed_ms'])
            jf.write(json.dumps(r,allow_nan=False)+'\n')
            writer.writerow({k:r.get(k) for k in cols})
            n+=1
    summary=dict(case=str(a.case.resolve()),frames=n,counts=dict(counts),up=up,
                 algorithm=a.algorithm,every=a.every,stride=a.stride,max_frames=a.max_frames,
                 frames_with=dict(frame_counts),geometry_ms_p95=float(np.percentile(geometry_elapsed,95)) if geometry_elapsed else None,
                 gravity_source='ASSUMED_LEVEL' if a.assume_level else 'USER_VECTOR' if up else 'NONE',
                 roi=a.roi,distance_m=a.distance_m,depth_topic=a.depth_topic,info_topic=a.info_topic,
                 valid_fraction_median=float(np.median(fractions)) if n else None,
                 roi_valid_fraction_median=float(np.median(roi_fractions)) if roi_fractions else None,
                 processing_ms_p95=float(np.percentile(elapsed,95)) if n else None,
                 processing_ms_p50=float(np.median(elapsed)) if n else None,
                 note='Offline sampled candidate counts, not ground-truth accuracy; depth grid may be aligned/upscaled.')
    (a.out/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(json.dumps(summary,indent=2,ensure_ascii=False))
    if not n:
        raise SystemExit('No depth frames found; verify topic and recording')


if __name__=='__main__':
    main()

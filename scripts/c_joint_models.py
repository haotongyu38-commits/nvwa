#!/usr/bin/env python3
"""Synchronize the four authoritative B54 engines into this C checkout."""
import argparse, hashlib, json, os, shutil, tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
NAMES=("box_pose","box_seg","stone","logo")
def digest(p):
    h=hashlib.sha256()
    with p.open("rb") as f:
        for b in iter(lambda:f.read(1024*1024),b""):h.update(b)
    return h.hexdigest()
def manifest(root):
    result={}
    for k in NAMES:
        p=root/k/"best.engine"
        if not p.is_file() or p.stat().st_size==0:raise ValueError("missing engine: "+str(p))
        result[k]={"sha256":digest(p),"size":p.stat().st_size}
    return result
def sync(src,dst):
    if dst.resolve()!=dst.absolute():raise ValueError("refuse symlinked destination root")
    if src.resolve()==dst.resolve():raise ValueError("source and destination must differ")
    wanted=manifest(src)
    dst.mkdir(parents=True,exist_ok=True)
    for k in NAMES:
        srcp=src/k/"best.engine";out=dst/k/"best.engine"
        out.parent.mkdir(parents=True,exist_ok=True)
        if out.parent.resolve()!=dst.resolve()/k or out.is_symlink():raise ValueError("refuse symlinked destination")
        if out.is_file() and digest(out)==wanted[k]["sha256"]:continue
        with tempfile.NamedTemporaryFile(dir=out.parent,delete=False) as f:tmp=Path(f.name)
        try:
            shutil.copyfile(srcp,tmp)
            if digest(tmp)!=wanted[k]["sha256"]:raise ValueError("source changed while copying")
            os.replace(tmp,out)
        finally:tmp.unlink(missing_ok=True)
    if manifest(dst)!=wanted:raise ValueError("destination verification failed")
    m=dst/"c_joint_manifest.json"
    with tempfile.NamedTemporaryFile(mode="w",dir=dst,delete=False) as f:
        json.dump({"source":str(src.resolve()),"models":wanted},f,indent=2);tmp=Path(f.name)
    os.replace(tmp,m)
    return wanted
def check(dst):
    if dst.resolve()!=dst.absolute():raise ValueError("refuse symlinked destination root")
    m=json.loads((dst/"c_joint_manifest.json").read_text())
    actual=manifest(dst)
    if actual!=m["models"]:raise ValueError("engine differs from manifest; resync B54")
    src=Path(m["source"])
    if not src.is_dir():raise ValueError("authoritative B54 source unavailable; cannot verify current engines")
    if manifest(src)!=actual:raise ValueError("B54 source changed; resync before launch")
    return actual
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode",choices=("sync","check"));p.add_argument("--source",type=Path,default=Path("/data/workspace/nvwa_b54/models/b54"))
    a=p.parse_args();dst=ROOT/"models/b54"
    print(json.dumps(sync(a.source,dst) if a.mode=="sync" else check(dst),indent=2))
if __name__=="__main__":main()

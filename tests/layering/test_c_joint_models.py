from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"scripts"))
from c_joint_models import sync,check,NAMES
import pytest
def test_new_engine_replaces_old(tmp_path):
    src=tmp_path/"b";dst=tmp_path/"c"
    for k in NAMES:
        p=src/k/"best.engine";p.parent.mkdir(parents=True);p.write_bytes(b"new"+k.encode())
        q=dst/k/"best.engine";q.parent.mkdir(parents=True);q.write_bytes(b"old")
    assert sync(src,dst)==check(dst)
    assert (dst/"box_pose/best.engine").read_bytes()==b"newbox_pose"
    (src/"box_pose/best.engine").write_bytes(b"newer")
    with pytest.raises(ValueError):check(dst)
    sync(src,dst);assert (dst/"box_pose/best.engine").read_bytes()==b"newer"

def test_missing_authoritative_source_and_symlink_refused(tmp_path):
    src=tmp_path/"b";dst=tmp_path/"c"
    for k in NAMES:
        p=src/k/"best.engine";p.parent.mkdir(parents=True);p.write_bytes(b"new")
    sync(src,dst)
    src.rename(tmp_path/"moved")
    with pytest.raises(ValueError):check(dst)
    link=tmp_path/"link";link.symlink_to(dst,target_is_directory=True)
    with pytest.raises(ValueError):sync(tmp_path/"moved",link)

from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
def test_no_unverified_gravity_consumer():
    s=(ROOT/"scripts/c_joint_spatial.py").read_text()
    assert 'gravity_status' in s and 'UNVERIFIED' in s
    assert 'optical_up_candidate' not in s
    p=(ROOT/"nvwa_br/nvwa_br_tensorrt/src/tensorrt_box_pipeline_node.cpp").read_text()
    assert 'c_optical_up_candidate' not in p

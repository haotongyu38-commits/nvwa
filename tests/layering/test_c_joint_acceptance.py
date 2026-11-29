import importlib.util
from pathlib import Path
p=Path(__file__).resolve().parents[2]/"scripts/c_joint_acceptance.py"
s=importlib.util.spec_from_file_location("accept",p)
m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
counts=dict(rgb=100,depth=100,imu=200,raw_lio=50,lidar=50)
def test_transport_never_certifies_fusion():
    x=m.assess(counts,0)
    assert x["L1_concurrent"]["status"]=="PASS"
    assert x["L2_live_fusion"]["status"]==x["L3_spatial_accuracy"]["status"]=="NOT_RUN"
def test_live_requires_actual_target_and_coverage():
    live=dict(rgb_total=100,rgb_valid=95,calibration_valid=True,spatial_valid=4,healthy_at_end=True,wait_p95_ms=120)
    assert m.assess(counts,0,live)["L2_live_fusion"]["status"]=="PASS"
    for key,value in [("rgb_valid",50),("spatial_valid",0),("healthy_at_end",False),("wait_p95_ms",151)]:
        assert m.assess(counts,0,dict(live,**{key:value}))["L2_live_fusion"]["status"]=="FAIL"
    assert m.assess(counts,0,dict(live,calibration_valid=False))["L2_live_fusion"]["status"]=="NOT_RUN"
    assert m.assess(counts,1,live)["L2_live_fusion"]["status"]=="FAIL"
    assert m.assess(counts,0,live,{"passed":True})["L3_spatial_accuracy"]["status"]=="REVIEW_REQUIRED"

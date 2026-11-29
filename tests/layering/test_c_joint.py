"""Pure offline C integration guard tests; never imply hardware certification."""
import importlib.util
from pathlib import Path
import pytest
ROOT=Path(__file__).resolve().parents[2]

def load(name):
    spec=importlib.util.spec_from_file_location(name,ROOT/"scripts"/(name+".py"))
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

def test_lidar_pair_requires_exact_interface():
    f=load("c_joint_lidar_config").valid_pair
    f("192.168.1.50","192.168.1.119",["192.168.1.50/24"])
    for h,l,ifs in [("192.168.1.50","192.168.1.119",["192.168.1.51/24"]),("192.168.1.50","192.168.2.19",["192.168.1.50/24"]),("0.0.0.0","192.168.1.19",[])]:
        with pytest.raises(ValueError): f(h,l,ifs)

def test_calibration_unknown_and_bad_quaternion_rejected(tmp_path):
    f=load("c_joint_calibration").validate
    with pytest.raises(ValueError): f({"verified":False},tmp_path)
    report=tmp_path/"test-only.txt"
    report.write_text("synthetic test fixture, not hardware evidence")
    d={"verified":True,"rigid_mount":True,"parent_frame":"body","optical_frame":"wrist_color_optical_frame","version":"test","device_identity":{"mid360_serial":"test1","d455_serial":"test2"},"source_report":report.name,"translation_m":[0,0,0],"quaternion_xyzw":[0,0,0,1]}
    assert f(d,tmp_path).startswith("wrist_color_optical_frame test ")
    d["quaternion_xyzw"]=[0,0,0,2]
    with pytest.raises(ValueError): f(d,tmp_path)

def test_time_bracket_no_extrapolation_or_rollback():
    f=load("c_joint_probe").bracket
    assert f([50_000_000,150_000_000],[0,100_000_000])["coverage"]==.5
    assert f([50_000_000],[100_000_000,0])["status"]=="NON_MONOTONIC"
    assert f([100_000_000],[0,300_000_000])["coverage"]==0

def test_mid360_19_template_is_not_a_real_device():
    import yaml,json
    d=ROOT/"nvwa_br/nvwa_br_localization/nvwa_lidar_bringup/config"
    p=yaml.safe_load((d/"lidar_profiles.yaml").read_text())["profiles"]["mid360_19"]
    j=json.loads((d/"lidar/MID360_19_config.json").read_text())
    assert p["requires_confirmation"] is True
    if p["confirmed"] is not True:
        assert p["host_ip"]==p["lidar_ip"]=="0.0.0.0"
        assert j["lidar_configs"][0]["ip"]=="0.0.0.0"
    else:
        assert j["lidar_configs"][0]["ip"]==p["lidar_ip"]

"""Startup configuration adapter ONLY; no image processing or runtime node."""
import math
import os
import sys
import yaml
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]

def read(path):
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    def obj(data, keys):
        if not isinstance(data, dict) or set(data) != set(keys):
            raise ValueError("unexpected or missing YAML keys: " + str(keys))
        return data
    def choice(x, values):
        if x not in values: raise ValueError(f"expected one of {values}, got {x}")
        return x
    def number(x, lo, hi, integer=False):
        if type(x) not in (int, float) or (integer and type(x) is not int) or not math.isfinite(x) or not lo <= x <= hi:
            raise ValueError(f"invalid number {x}, expected {lo}..{hi}")
        return str(x if integer else float(x))
    def flag(x):
        if type(x) is not bool: raise ValueError("expected YAML boolean")
        return "1" if x else "0"
    def string(x):
        if not isinstance(x,str) or not x or any(c in x for c in "\r\n\0"): raise ValueError("invalid string")
        return x
    import re
    def profile(x):
        if not re.fullmatch(r"[1-9][0-9]*x[1-9][0-9]*x30",string(x)):
            raise ValueError("camera profile must use 30 FPS (current sync contract)")
        return x
    required_top={"team_color","target_tower","mode","ros_domain_id","transport","camera","models","geometry","debug"}
    if not isinstance(cfg,dict) or not required_top<=set(cfg) or not set(cfg)<=required_top|{"stability"}:
        raise ValueError("unexpected or missing top-level YAML keys")
    # Backward compatible with an existing locally modified camera YAML.
    # Defaults apply when the new section is absent.
    stability=cfg.get("stability",{})
    defaults={"display_kalman":True,"rigid_depth_track":False,"experimental_joint_top":False,"jitter_audit":True}
    if not isinstance(stability,dict) or not set(stability)<=set(defaults):
        raise ValueError("unexpected stability keys")
    stability={**defaults,**stability}
    switches={env:flag(stability[key]) for key,env in (
        ("display_kalman","B54_DISPLAY_KALMAN"),
        ("rigid_depth_track","B54_RIGID_DEPTH_TRACK"),
        ("experimental_joint_top","B54_EXPERIMENTAL_JOINT_TOP"),
        ("jitter_audit","B54_JITTER_AUDIT"))}
    c=obj(cfg["camera"],["color_profile","depth_profile","fixed_fps"])
    m=cfg["models"]
    model_keys={"pose_engine","seg_engine","pose_confidence","seg_confidence","preprocess_threads","max_frame_age_s"}
    if not isinstance(m,dict) or not model_keys<=set(m) or not set(m)<=model_keys|{"observation_mode","roi_pose_engine"}:
        raise ValueError("unexpected or missing model keys")
    observation_mode=choice(m.get("observation_mode","legacy"),["legacy","r9_det_seg","r9_three_models"])
    roi_engine=""
    if observation_mode=="r9_three_models":
        if os.environ.get("B132_MODEL_DIR"):
            from b132_bundle import FILES
            directory = Path(os.environ["B132_MODEL_DIR"]).resolve()
            m = {**m, **{key: str(directory / name) for key, name in FILES.items()}}
        roi_engine=str((ROOT / string(m.get("roi_pose_engine",""))).resolve())
        if not Path(roi_engine).is_file(): raise ValueError("missing ROI TensorRT engine: "+roi_engine)
    elif "roi_pose_engine" in m:
        raise ValueError("roi_pose_engine requires r9_three_models")
    g=cfg["geometry"]
    required={"assume_level","assume_split_model","sync_tolerance_ms","experimental_stride","optical_up"}
    if not isinstance(g,dict) or not required<=set(g) or not set(g)<=required|{"flip_base_frame","flip_preferred_axis"}:
        raise ValueError("unexpected or missing geometry keys")
    frame=string(g.get("flip_base_frame","base_link"))
    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_/]*",frame): raise ValueError("invalid flip_base_frame")
    preferred=choice(g.get("flip_preferred_axis","x"),["x","y"])
    v=obj(cfg["debug"],["show","console_stats"])
    up=g["optical_up"]
    if not isinstance(up,list) or len(up) not in (0,3): raise ValueError("optical_up must be [] or a 3-vector")
    u=",".join(number(x,-1.,1.) for x in up)
    if up and sum(x*x for x in up)<1e-8: raise ValueError("optical_up is zero")
    team=choice(cfg["team_color"],["red","blue"])
    return dict(**switches,B53_TARGET_UP=team.upper()+"_UP",B53_TARGET_TOWER=number(cfg["target_tower"],0,8,True),
      B54_MODE=choice(cfg["mode"],["dual","compare","geometry"]),ROS_DOMAIN_ID=number(cfg["ros_domain_id"],0,232,True),
      B53_TRANSPORT=choice(cfg["transport"],["ipc","dds"]),B53_COLOR_PROFILE=profile(c["color_profile"]),
      B53_DEPTH_PROFILE=profile(c["depth_profile"]),B53_FIXED_CAMERA_FPS=flag(c["fixed_fps"]),
      POSE_ENGINE=str((ROOT / string(m["pose_engine"])).resolve()),SEG_ENGINE=str((ROOT / string(m["seg_engine"])).resolve()),
      B56_OBSERVATION_MODE=observation_mode,B56_ROI_ENGINE=roi_engine,
      B53_POSE_CONFIDENCE=number(m["pose_confidence"],.01,1.),B53_SEG_CONFIDENCE=number(m["seg_confidence"],.01,1.),
      B53_PREPROCESS_THREADS=number(m["preprocess_threads"],1,16,True),B53_MAX_FRAME_AGE=number(m["max_frame_age_s"],.05,1.),
      B53_ASSUME_LEVEL=flag(g["assume_level"]),B53_ASSUME_SPLIT_MODEL=flag(g["assume_split_model"]),
      B53_SYNC_MS=number(g["sync_tolerance_ms"],0.,16.),B54_STRIDE=number(g["experimental_stride"],2,16,True),
      B54_UP=u,B54_FLIP_BASE_FRAME=frame,B54_FLIP_PREFERRED_AXIS=preferred,B53_SHOW_DEBUG=flag(v["show"]),B53_CONSOLE_STATS=flag(v["console_stats"]))

if __name__ == "__main__":
    try:
        result=read(sys.argv[1])
        for k,v in result.items(): print(f"{k}={v}")
    except (OSError,ValueError,TypeError,yaml.YAMLError) as e:
        print(f"[B54] Invalid bringup config: {e}",file=sys.stderr)
        sys.exit(2)

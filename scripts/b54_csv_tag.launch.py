"""Reuse existing D455 color stream; no second camera or Python detector."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    root=Path(__file__).resolve().parents[1]
    cfg=root/"nvwa_optical_tag/config/csv_demo.yaml"
    csv=root/"nvwa_optical_tag/config/messages.csv"
    import yaml
    p=yaml.safe_load(cfg.read_text(encoding="utf-8"))["br_optical_receiver"]["ros__parameters"]
    camera=yaml.safe_load((root/"configs/bringup/b54_camera.yaml").read_text(encoding="utf-8"))["camera"]["color_profile"]
    width,height,_=map(int,camera.split("x"))
    if (width,height)!=(p["image_width"],p["image_height"]):
        raise ValueError("csv_demo.yaml image dimensions must match B54 camera profile")
    detector=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"scripts/br_isaac_tag.launch.py")),
        launch_arguments={"image_topic":"/br/wrist/color/image_raw","camera_info_topic":p["camera_info_topic"],
          "detections_topic":p["detections_topic"],"camera_id":"wrist_demo","tag_size_m":str(p["fixed_tag_edge_m"])}.items())
    receiver=Node(package="nvwa_optical_tag",executable="br_optical_receiver",name="br_optical_receiver",
        parameters=[str(cfg),{"csv_path":str(csv)}],output="screen")
    return LaunchDescription([detector,receiver])

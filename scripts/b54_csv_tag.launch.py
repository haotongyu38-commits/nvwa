"""Reuse existing D455 color stream; no second camera or Python detector."""
from pathlib import Path
import os
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    root=Path(__file__).resolve().parents[1]
    cfg=root/"nvwa_optical_tag/config/csv_demo.yaml"
    csv=root/"nvwa_optical_tag/config/messages.csv"
    import yaml
    settings=yaml.safe_load(cfg.read_text(encoding="utf-8"))
    p=settings["br_optical_receiver"]["ros__parameters"]
    preview=settings["br_apriltag_preview"]["ros__parameters"]
    camera_cfg=Path(os.environ.get("B54_CAMERA_CONFIG",str(root/"configs/bringup/b54_camera.yaml")))
    camera=yaml.safe_load(camera_cfg.read_text(encoding="utf-8"))["camera"]["color_profile"]
    width,height,_=map(int,camera.split("x"))
    dimensions={"image_width":width,"image_height":height}
    detector=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/"scripts/br_isaac_tag.launch.py")),
        launch_arguments={"image_topic":preview["image_topic"],"camera_info_topic":p["camera_info_topic"],
          "detections_topic":p["detections_topic"],"camera_id":"wrist_demo","tag_size_m":str(p["fixed_tag_edge_m"])}.items())
    receiver=Node(package="nvwa_optical_tag",executable="br_optical_receiver",name="br_optical_receiver",
        parameters=[str(cfg),{"csv_path":str(csv)},dimensions],output="screen")
    viewer=Node(package="nvwa_optical_tag",executable="br_apriltag_preview",name="br_apriltag_preview",
        parameters=[str(cfg),{"csv_path":str(csv),"camera_info_topic":p["camera_info_topic"],
                    "detections_topic":p["detections_topic"],"fixed_tag_edge_m":float(p["fixed_tag_edge_m"])}],
        output="screen")
    # Do not leave the joint session appearing healthy if the preview or receiver dies.
    watched=[(receiver,"AprilTag receiver")]
    nodes=[detector,receiver]
    if os.environ.get("B53_SHOW_DEBUG","1")=="1":
        watched.append((viewer,"AprilTag preview"));nodes.append(viewer)
    guards=[RegisterEventHandler(OnProcessExit(target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason=name+" exited"))]))
        for node,name in watched]
    return LaunchDescription([*guards,*nodes])

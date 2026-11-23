"""Publish immutable map->tower_site_NN static frames from measured official field YAML."""
from pathlib import Path
import math
import rclpy
import yaml
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped
from nvwa_common.site_frames import parse_sites

class SiteFrames(Node):
    def __init__(self):
        super().__init__("nvwa_tower_site_frames")
        self.declare_parameter("field_yaml","")
        file=str(self.get_parameter("field_yaml").value)
        if not file or not Path(file).exists():
            self.get_logger().warning("No verified field YAML; no static tower sites published")
            return
        sites=parse_sites(yaml.safe_load(Path(file).read_text()))
        if not sites:
            self.get_logger().warning("No measured tower site positions; publish nothing")
            return
        self.broadcaster=StaticTransformBroadcaster(self)
        transforms=[]
        for id_,xyz,yaw in sites:
            tr=TransformStamped()
            tr.header.stamp=self.get_clock().now().to_msg()
            tr.header.frame_id="map"
            tr.child_frame_id="tower_site_%02d" % id_
            tr.transform.translation.x=xyz[0]
            tr.transform.translation.y=xyz[1]
            tr.transform.translation.z=xyz[2]
            tr.transform.rotation.z=math.sin(yaw/2)
            tr.transform.rotation.w=math.cos(yaw/2)
            transforms.append(tr)
        self.broadcaster.sendTransform(transforms)
        self.get_logger().info("Published 8 immutable tower-site frames")

def main(args=None):
    rclpy.init(args=args)
    node=SiteFrames()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

"""BR ROS 2 tower-state service and event source.

Only emits facts. It never sends a chassis/motor/arm command.
Reference snapshots are written ONLY after verified tower construction.
The 'tower_NN_observed' transform is dynamic (not /tf_static).
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from nvwa_interfaces.msg import TowerState, TowerEvent
from nvwa_common.tower import TowerObservation, TowerRegistry

def to_observation(msg):
    ts=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    p=msg.observed_pose.pose.position
    return TowerObservation(
        tower_id=int(msg.tower_id),stamp=ts,
        layers=tuple(msg.layers_bottom_to_top),
        top_orientation=msg.top_orientation,
        confidence=float(msg.confidence),
        pose_xyyaw=(float(p.x),float(p.y),0.0))

def valid_pose(msg):
    p=msg.observed_pose.pose.position
    q=msg.observed_pose.pose.orientation
    v=(p.x,p.y,p.z,q.x,q.y,q.z,q.w)
    return (all(math.isfinite(x) for x in v) and
            abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.0)<0.1)


def to_transform(msg, child):
    transform=TransformStamped()
    transform.header=msg.header
    transform.child_frame_id=child
    pose=msg.observed_pose.pose
    transform.transform.translation.x=pose.position.x
    transform.transform.translation.y=pose.position.y
    transform.transform.translation.z=pose.position.z
    transform.transform.rotation=pose.orientation
    return transform

class TowerMonitor(Node):
    def __init__(self):
        super().__init__("nvwa_tower_monitor")
        self.declare_parameter("required_confirmations",3)
        self.declare_parameter("min_confidence",0.8)
        self.registry=TowerRegistry(
            required_frames=int(self.get_parameter("required_confirmations").value),
            min_confidence=float(self.get_parameter("min_confidence").value))
        self.events=self.create_publisher(TowerEvent,"/br/tower/events",10)
        self.broadcaster=TransformBroadcaster(self)
        self.static_broadcaster=StaticTransformBroadcaster(self)
        self.create_subscription(TowerState,"/br/tower/finished_reference",self.on_finished,10)
        self.create_subscription(TowerState,"/br/tower/observed",self.on_observed,10)
        self.get_logger().info("Tower monitor ready: observations are not actions")

    def on_finished(self,msg):
        if not msg.verified or not 1 <= msg.tower_id <= 8:
            self.get_logger().warning("Rejected unverified tower reference")
            return
        if msg.header.frame_id!="map" or not valid_pose(msg):
            self.get_logger().warning("Cannot save immutable reference outside verified map frame")
            return
        self.registry.finish(to_observation(msg))
        version=self.registry.version[msg.tower_id]
        immutable_frame="tower_%02d_reference_v%d" % (msg.tower_id,version)
        self.static_broadcaster.sendTransform(to_transform(msg,immutable_frame))

    def on_observed(self,msg):
        if (not msg.verified or not 1 <= msg.tower_id <= 8 or
                not msg.header.frame_id or msg.header.stamp.sec==0):
            return
        obs=to_observation(msg)
        event=self.registry.observe(obs)
        if obs.confidence>=self.registry.min_confidence and valid_pose(msg):
            self.broadcaster.sendTransform(
                to_transform(msg,"tower_%02d_observed" % msg.tower_id))
        if event is not None:
            out=TowerEvent()
            out.header=msg.header
            out.event_id="%s:%s:%s" % (event["tower_id"],event["version"],event["type"])
            out.tower_id=event["tower_id"]
            out.event_type=event["type"]
            out.prior_version=event["version"]-1
            out.current_version=event["version"]
            out.confidence=msg.confidence
            out.reason="confirmed by repeated verified observation"
            self.events.publish(out)
            self.get_logger().warning("Tower event: %s" % out.event_id)

def main(args=None):
    rclpy.init(args=args)
    node=TowerMonitor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

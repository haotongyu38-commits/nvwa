"""TR monocular MEIC LOGO relative pose; no velocity output or control authority."""
import math
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import PoseWithCovarianceStamped
from nvwa_interfaces.msg import LogoCorners
from nvwa_common.meic_logo_pose import estimate_logo_pose

def rotation_to_quat(R):
    trace=float(np.trace(R))
    if trace>0:
        s=math.sqrt(trace+1)*2
        w=.25*s;x=(R[2,1]-R[1,2])/s
        y=(R[0,2]-R[2,0])/s;z=(R[1,0]-R[0,1])/s
    elif R[0,0]>R[1,1] and R[0,0]>R[2,2]:
        s=math.sqrt(max(0,1+R[0,0]-R[1,1]-R[2,2]))*2
        w=(R[2,1]-R[1,2])/s;x=.25*s
        y=(R[0,1]+R[1,0])/s;z=(R[0,2]+R[2,0])/s
    elif R[1,1]>R[2,2]:
        s=math.sqrt(max(0,1+R[1,1]-R[0,0]-R[2,2]))*2
        w=(R[0,2]-R[2,0])/s;x=(R[0,1]+R[1,0])/s
        y=.25*s;z=(R[1,2]+R[2,1])/s
    else:
        s=math.sqrt(max(0,1+R[2,2]-R[0,0]-R[1,1]))*2
        w=(R[1,0]-R[0,1])/s;x=(R[0,2]+R[2,0])/s
        y=(R[1,2]+R[2,1])/s;z=.25*s
    norm=math.sqrt(x*x+y*y+z*z+w*w)
    return x/norm,y/norm,z/norm,w/norm

class MeicLogoPoseNode(Node):
    def __init__(self):
        super().__init__("tr_meic_logo_pose")
        self.declare_parameter("logo_width_m",0.)
        self.declare_parameter("logo_height_m",0.)
        self.declare_parameter("min_confidence",.8)
        self.width=float(self.get_parameter("logo_width_m").value)
        self.height=float(self.get_parameter("logo_height_m").value)
        self.conf=float(self.get_parameter("min_confidence").value)
        self.K=None;self.dist=None
        self.create_subscription(CameraInfo,"/tr/camera/camera_info",self.on_camera,10)
        self.create_subscription(LogoCorners,"/tr/vision/meic_logo_corners",self.on_corners,10)
        self.pub=self.create_publisher(PoseWithCovarianceStamped,"/tr/vision/meic_logo_pose",10)
        if self.width<=0 or self.height<=0:
            self.get_logger().warning("MEIC LOGO physical size unset: safe disabled")

    def on_camera(self,msg):
        self.K=np.asarray(msg.k,float).reshape(3,3)
        self.dist=np.asarray(msg.d,float)

    def on_corners(self,msg):
        if self.K is None or self.width<=0 or self.height<=0:
            return
        if msg.confidence<self.conf or msg.label!="MEIC_LOGO":
            return
        xy=np.array([[p.x,p.y] for p in msg.corners],float)
        pose=estimate_logo_pose(xy,self.K,self.dist,self.width,self.height)
        if pose["status"]!="VALID":
            self.get_logger().debug("MEIC pose rejected: "+pose["status"])
            return
        rot=cv2.Rodrigues(pose["rvec"])[0]
        quat=rotation_to_quat(rot)
        out=PoseWithCovarianceStamped()
        out.header=msg.header
        if not out.header.frame_id:
            return
        out.pose.pose.position.x=float(pose["tvec"][0])
        out.pose.pose.position.y=float(pose["tvec"][1])
        out.pose.pose.position.z=float(pose["tvec"][2])
        (out.pose.pose.orientation.x,out.pose.pose.orientation.y,
         out.pose.pose.orientation.z,out.pose.pose.orientation.w)=quat
        # Conservative uncalibrated covariance: downstream must not treat as precise.
        for i in range(6):
            out.pose.covariance[i*6+i]=1.0
        self.pub.publish(out)

def main(args=None):
    rclpy.init(args=args);node=MeicLogoPoseNode()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()

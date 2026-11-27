"""Display actual C++ node results, joined by exact acquisition header."""
import time
from collections import OrderedDict
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from diagnostic_msgs.msg import DiagnosticArray
from nvwa_interfaces.msg import CuboidKeypoints

NAMES = ['block350_red', 'block350_blue', 'top200']
def key(h):
    return (h.frame_id, h.stamp.sec, h.stamp.nanosec)
def fields(s):
    return {v.key: v.value for v in s.values}
def put(cache,k,v):
    cache[k]=v
    while len(cache)>30:
        cache.popitem(last=False)

class View(Node):
    def __init__(self):
        super().__init__('b53_camera_view')
        self.images=OrderedDict()
        self.poses=OrderedDict()
        self.segs=OrderedDict()
        self.status=OrderedDict()
        self.stats={}
        self.last_log=0.
        self.last_image=0.
        self.create_subscription(Image,'/br/wrist/color/image_raw',self.image,qos_profile_sensor_data)
        self.create_subscription(CuboidKeypoints,'/br/vision/cuboid_keypoints',self.pose,10)
        self.create_subscription(DiagnosticArray,'/br/diagnostics/cuboid_frame_status',self.frame,10)
        self.create_subscription(DiagnosticArray,'/br/diagnostics/cuboid_inference_stats',self.stat,10)
        self.create_subscription(DiagnosticArray,'/br/diagnostics/seg_frame',self.seg,10)
    def image(self,m):
        if m.encoding not in ('rgb8','bgr8') or m.step < m.width*3:
            return
        a=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
        a=cv2.cvtColor(a,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else a.copy()
        put(self.images,key(m.header),(time.monotonic(),a))
        self.last_image=time.monotonic()
    def pose(self,m):
        k=key(m.header)
        d=self.poses.get(k,{})
        d[m.detection_index]=m
        put(self.poses,k,d)
    def frame(self,m):
        if m.status:
            put(self.status,key(m.header),(m.status[0].message,fields(m.status[0])))
    def stat(self,m):
        for s in m.status:
            if s.hardware_id=='wrist_color_optical_frame':
                self.stats=fields(s)
    def seg(self,m):
        if m.status:
            put(self.segs,key(m.header),m.status)
    def draw(self):
        now=time.monotonic()
        if not self.images or now-self.last_image>0.7:
            img=np.zeros((480,800,3),np.uint8)
            cv2.putText(img,'WAITING FOR LIVE CAMERA',(25,60),0,0.9,(0,180,255),2)
            cv2.imshow('B53 live C++ Pose + Seg',img)
            return
        # Small display buffer allows the two independent inference results to arrive.
        eligible=[k for k,(t,a) in self.images.items() if now-t>=0.12]
        k=eligible[-1] if eligible else next(reversed(self.images))
        t,a=self.images[k]
        img=a.copy()
        h,w=img.shape[:2]
        st=self.segs.get(k,[])
        seg_count=0
        if st:
            summary=fields(st[0])
            if summary.get('width')==str(w) and summary.get('height')==str(h):
                for s in st[1:]:
                    d=fields(s)
                    mask=np.zeros(h*w,np.uint8)
                    try:
                        for run in d.get('mask_runs','').split(','):
                            if not run: continue
                            start,length=map(int,run.split(':'))
                            if start<0 or length<1 or start+length>mask.size: raise ValueError('bad run')
                            mask[start:start+length]=1
                        m=mask.reshape(h,w).astype(bool)
                        img[m]=(img[m]*0.6+np.array([50,180,50])*0.4).astype(np.uint8)
                        seg_count+=1
                    except ValueError:
                        continue
        poses=self.poses.get(k,{})
        for p in poses.values():
            x,y,bw,bh=p.bbox.x_offset,p.bbox.y_offset,p.bbox.width,p.bbox.height
            name=NAMES[p.class_id] if p.class_id<len(NAMES) else str(p.class_id)
            cv2.rectangle(img,(x,y),(x+bw,y+bh),(0,220,255),2)
            cv2.putText(img,f'{name} {p.confidence:.2f}',(x,max(20,y-6)),0,.6,(0,220,255),2)
            for i,(pt,c) in enumerate(zip(p.keypoints,p.keypoint_confidence)):
                if not np.isfinite([pt.x,pt.y,c]).all() or not (0<=pt.x<w and 0<=pt.y<h): continue
                xy=(int(pt.x),int(pt.y))
                color=(0,255,0) if c>=.5 else (0,100,255)
                cv2.circle(img,xy,5,color,-1 if c>=.5 else 1)
                cv2.putText(img,f'{i}:{c:.2f}',(xy[0]+5,xy[1]-5),0,.45,color,1)
        status=self.status.get(k,('POSE PENDING',{}))[0]
        seg_status=st[0].message if st else 'SEG PENDING'
        line=f'Pose {len(poses)} | Mask {seg_count} | {status}'
        cv2.putText(img,line,(10,25),0,.65,(255,255,255),2)
        cv2.putText(img,seg_status,(10,50),0,.55,(255,255,255),1)
        cv2.imshow('B53 live C++ Pose + Seg',img)
        if now-self.last_log>=1:
            self.last_log=now
            print(f'input={self.stats.get("input_fps","?")} fps infer={self.stats.get("inference_fps","?")} fps p95={self.stats.get("capture_to_publish_p95_ms","?")} ms | {line} | {seg_status}',flush=True)

def main():
    rclpy.init()
    node=View()
    cv2.namedWindow('B53 live C++ Pose + Seg',cv2.WINDOW_NORMAL)
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.01)
            node.draw()
            if cv2.waitKey(1)&255 in (27,ord('q')): break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__':
    main()

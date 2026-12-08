"""Video-only output: native geometry panel + exact raw network trace.
No model invocation, ROS dependency, image feedback or geometry changes.
"""
import csv
import math

class ReplayVideo:
    def __init__(self, dest, fps):
        import cv2
        import numpy as np
        self.cv2,self.np=cv2,np
        self.dest=dest
        self.fps=float(fps)
        if not math.isfinite(self.fps) or not 1<=self.fps<=30:
            raise ValueError("Invalid recorded FPS")
        self.writer=None
        self.shape=None
        self.count=0
        self.first_stamp=None
        self.partial=dest/"replay.partial.mp4"
        self.index_file=(dest/"video_frames.csv").open("w",encoding="utf-8",newline="")
        self.index=csv.writer(self.index_file)
        self.index.writerow(("video_frame","dataset_frame_id","stamp_ns","capture_elapsed_s","nominal_video_s"))

    def bgr(self,msg):
        np,cv2=self.np,self.cv2
        w,h,step=int(msg.width),int(msg.height),int(msg.step)
        if msg.encoding not in ("rgb8","bgr8") or not 0<w<=4096 or not 0<h<=4096 or step<w*3 or len(msg.data)<step*h:
            raise ValueError("Invalid replay video image encoding/grid")
        raw=np.frombuffer(msg.data,dtype=np.uint8,count=step*h).reshape(h,step)
        image=raw[:,:w*3].reshape(h,w,3)
        return cv2.cvtColor(image,cv2.COLOR_RGB2BGR) if msg.encoding=="rgb8" else image.copy()

    def add(self, frame_id, stamp_ns, rgb, geometry, status):
        cv2,np=self.cv2,self.np
        if frame_id!=self.count:raise ValueError("Noncontiguous video frame IDs")
        panel=self.bgr(geometry)
        h,w=panel.shape[:2]
        raw=cv2.resize(self.bgr(rgb),(w,h),interpolation=cv2.INTER_AREA)
        sx,sy=w/rgb.width,h/rgb.height
        def values(text,n):
            try:
                a=[float(x) for x in text.split(",")]
                return a if len(a)==n and all(math.isfinite(x) for x in a) else None
            except (ValueError,AttributeError):
                return None
        # These are raw model inputs from this very geometry trace, not
        # synthesized masks, recovered geometry, or a second inference.
        for row in status:
            name=row["name"]
            if name not in ("b54/trace/geometry_seg_input","b54/trace/geometry_pose_input"):continue
            v=row["values"]
            box=values(v.get("box"),4)
            if box is None:continue
            seg=name.endswith("seg_input")
            color=(80,205,255) if seg else (95,240,110)
            x1,y1,x2,y2=box
            pt=lambda x,y:(int(round(x*sx)),int(round(y*sy)))
            a,b=pt(x1,y1),pt(x2,y2)
            a=(max(0,min(w-1,a[0])),max(0,min(h-1,a[1])))
            b=(max(0,min(w-1,b[0])),max(0,min(h-1,b[1])))
            cv2.rectangle(raw,a,b,color,1)
            label=("S" if seg else "P")+v.get("index","?")+" c"+v.get("class","?")+(" M" if v.get("merged")=="true" else "")
            cv2.putText(raw,label,(a[0],max(12,min(h-2,a[1]+(11 if seg else -3)))),cv2.FONT_HERSHEY_SIMPLEX,.36,color,1,cv2.LINE_AA)
            if not seg:
                for j in range(8):
                    kp=values(v.get("kp"+str(j)),3)
                    if kp is None or kp[2]<=0 or not (0<=kp[0]<rgb.width and 0<=kp[1]<rgb.height):continue
                    at=pt(kp[0],kp[1])
                    cv2.circle(raw,at,3,color,-1 if kp[2]>=.5 else 1,cv2.LINE_AA)
                    cv2.putText(raw,str(j),(at[0]+3,at[1]-3),cv2.FONT_HERSHEY_SIMPLEX,.3,color,1,cv2.LINE_AA)
        if self.first_stamp is None:self.first_stamp=stamp_ns
        elapsed=(stamp_ns-self.first_stamp)/1e9
        # Never cover the original geometry overlay, including its banners.
        canvas=np.zeros((h+28,2*w,3),dtype=np.uint8)
        canvas[28:,:w]=raw
        canvas[28:,w:]=panel
        cv2.putText(canvas,f"RAW P/S | frame {frame_id} | capture +{elapsed:.3f}s",(5,19),cv2.FONT_HERSHEY_SIMPLEX,.45,(240,240,240),1,cv2.LINE_AA)
        cv2.putText(canvas,"NATIVE GEOMETRY | SAME ACQUISITION",(w+5,19),cv2.FONT_HERSHEY_SIMPLEX,.45,(240,240,240),1,cv2.LINE_AA)
        if canvas.shape[0]%2:
            canvas=cv2.copyMakeBorder(canvas,0,1,0,0,cv2.BORDER_CONSTANT)
        shape=(canvas.shape[1],canvas.shape[0])
        if self.writer is None:
            self.shape=shape
            self.writer=cv2.VideoWriter(str(self.partial),cv2.VideoWriter_fourcc(*"mp4v"),self.fps,shape)
            if not self.writer.isOpened():raise RuntimeError("Cannot open OpenCV mp4v VideoWriter")
        if shape!=self.shape:raise ValueError("Geometry video dimensions changed")
        self.writer.write(canvas)
        self.index.writerow((self.count,frame_id,stamp_ns,f"{elapsed:.9f}",f"{self.count/self.fps:.9f}"))
        self.count+=1

    def close(self):
        if self.writer is not None:
            self.writer.release()
            self.writer=None
        if not self.index_file.closed:self.index_file.close()

    def finish(self, expected):
        self.close()
        if self.count!=expected:raise ValueError("Video count mismatch")
        cap=self.cv2.VideoCapture(str(self.partial))
        n=0
        try:
            if not cap.isOpened():raise RuntimeError("Cannot reopen video for validation")
            while True:
                ok,img=cap.read()
                if not ok:break
                if (img.shape[1],img.shape[0])!=self.shape:raise ValueError("Encoded video dimensions changed")
                n+=1
        finally:
            cap.release()
        if n!=expected:raise ValueError(f"Decoded video count {n} != {expected}")
        final=self.dest/"replay.mp4"
        self.partial.rename(final)
        return {"frames":n,"fps":self.fps,"duration_s":n/self.fps,
                "width":self.shape[0],"height":self.shape[1],
                "layout":"raw network trace | native geometry panel",
                "timebase":"nominal recorded FPS; exact capture stamps in video_frames.csv"}

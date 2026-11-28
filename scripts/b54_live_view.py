"""B54 live read-only RGB-D proposals. B53 is an independent visual comparison."""
import collections
import os
import sys
import threading
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from b54_depth_baseline import decode_depth, stamp
from b54_depth_core import depth_quality
import b54_depth_v2 as geo
from b53_debug_panel import chinese_font_path, _font

WINDOW="MEIC_nvwa_vision_debug"
W,H=640,360
GOOD={'TOP_SIZE_ONLY','BASE_SIZE_ONLY','TWO_BASE_HYPOTHESIS','PARTIAL_BASE','PARTIAL_TWO_BASE'}


def rgb_image(m):
    enc=m.encoding.lower()
    n={'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4,'mono8':1}.get(enc)
    if not n or m.step<m.width*n or len(m.data)<m.height*m.step:
        raise ValueError('unsupported RGB layout '+enc)
    a=np.ndarray((m.height,m.width,n),np.uint8,buffer=bytes(m.data),strides=(m.step,n,1))
    if enc=='bgr8': return a.copy()
    code={'rgb8':cv2.COLOR_RGB2BGR,'rgba8':cv2.COLOR_RGBA2BGR,
          'bgra8':cv2.COLOR_BGRA2BGR,'mono8':cv2.COLOR_GRAY2BGR}[enc]
    return cv2.cvtColor(a,code)


def nearest(cache,m):
    s=stamp(m)
    if s<=0 or not m.header.frame_id: return None
    return min((q for q in cache if q.header.frame_id==m.header.frame_id
                and stamp(q)>0 and abs(stamp(q)-s)<=12000000),
               key=lambda q:abs(stamp(q)-s),default=None)


def calibration(m,ci):
    k=np.asarray(ci.k,float).reshape(3,3); d=np.asarray(ci.d,float)
    if ((m.width,m.height)!=(ci.width,ci.height) or not np.isfinite(k).all()
        or k[0,0]<=0 or k[1,1]<=0 or not np.isfinite(d).all()
        or ci.distortion_model not in ('plumb_bob','rational_polynomial','')
        or len(d) not in (0,4,5,8,12,14) or (not ci.distortion_model and np.any(d))):
        raise ValueError('invalid aligned calibration')
    return k,d if d.size else None


def rgb_rois(rgb):
    h,w=rgb.shape[:2]; small=cv2.resize(rgb,(320,180))
    hsv=cv2.cvtColor(small,cv2.COLOR_BGR2HSV)
    mask=(cv2.inRange(hsv,(0,65,45),(18,255,255)) |
          cv2.inRange(hsv,(165,65,45),(179,255,255)) |
          cv2.inRange(hsv,(90,65,45),(140,255,255)))
    mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    _,_,stats,_=cv2.connectedComponentsWithStats(mask,connectivity=8)
    out=[]
    for x,y,ww,hh,area in stats[1:]:
        if area<100 or ww<7 or hh<7 or area>320*180*.6: continue
        pad=10
        out.append((int(area),(max(0,int((x-pad)*w/320)),max(0,int((y-pad)*h/180)),
                    min(w,int((x+ww+pad)*w/320)),min(h,int((y+hh+pad)*h/180)))))
    return [q for _,q in sorted(out,reverse=True)[:2]]


def estimate(z,rgb,k,d,up,stride,assist):
    start=time.monotonic()
    regions=geo.planes(z,k,d,up,stride)
    for p in regions: p['source']='DEPTH'
    pure=sum(p['hypothesis'] in GOOD for p in regions)
    # Additional foreground-local budget even if a background size candidate exists.
    if assist:
        for roi in rgb_rois(rgb):
            if time.monotonic()-start>.045: break
            for p in geo.planes(z,k,d,up,max(3,stride-1),max_planes=4,roi=roi):
                if p['hypothesis'] not in GOOD: continue
                if any(q['hypothesis'] in GOOD and
                       np.linalg.norm(np.asarray(q['center_m'])-p['center_m'])<.06 and
                       abs(q['width_m']-p['width_m'])<.04 and
                       abs(q['height_m']-p['height_m'])<.05 for q in regions): continue
                # ROI boundary is not necessarily an actual image crop.
                if p['hypothesis'].startswith('PARTIAL'): continue
                p['source']='RGB_ROI'; regions.append(p)
    return regions,geo.towers(regions,up),pure


class Live(Node):
    def __init__(self):
        super().__init__('b54_live_geometry')
        self.cv=threading.Condition()
        self.images=collections.deque(maxlen=5)
        self.depths=collections.deque(maxlen=5)
        self.infos=collections.deque(maxlen=8)
        self.pending=None; self.latest=None; self.raw=None; self.last_stamp=0
        self.closed=False; self.received=0; self.done=0; self.dropped=0; self.errors=0
        self.error=''; self.assist=os.getenv('B54_RGB_ASSIST','1')=='1'
        self.stride=int(os.getenv('B54_STRIDE','6'))
        if not 3<=self.stride<=16: raise ValueError('B54_STRIDE must be 3..16')
        vec=os.getenv('B54_UP','').strip()
        self.up=np.array([float(x) for x in vec.split(',')]) if vec else (
            np.array([0.,-1.,0.]) if os.getenv('B53_ASSUME_LEVEL','1')=='1' else None)
        if self.up is not None and (self.up.shape!=(3,) or not np.isfinite(self.up).all() or np.linalg.norm(self.up)<1e-8):
            raise ValueError('B54_UP must be X,Y,Z in optical frame')
        self.gravity='VECTOR' if vec else 'ASSUMED_LEVEL' if self.up is not None else 'NONE'
        qos=QoSProfile(depth=3,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image,'/br/wrist/color/image_raw',self.on_rgb,qos)
        self.create_subscription(Image,'/br/wrist/aligned_depth_to_color/image_raw',self.on_depth,qos)
        self.create_subscription(CameraInfo,'/br/wrist/color/camera_info',self.on_info,qos)
        self.worker=threading.Thread(target=self.run,name='b54-geometry')
        self.worker.start()

    def on_rgb(self,m):
        with self.cv:
            self.received+=1; self.raw=(m,time.monotonic())
            self.images.append(self.raw); self.match()

    def on_depth(self,m):
        with self.cv: self.depths.append(m); self.match()

    def on_info(self,m):
        with self.cv: self.infos.append(m); self.match()

    def match(self):
        for m,arrival in reversed(self.images):
            s=stamp(m)
            if s<=self.last_stamp: continue
            d=nearest(self.depths,m); k=nearest(self.infos,m)
            if d is None or k is None or abs(stamp(d)-stamp(k))>12000000: continue
            if (d.width,d.height)!=(m.width,m.height): continue
            self.last_stamp=s
            if self.pending is not None: self.dropped+=1
            self.pending=(m,d,k,arrival,self.assist); self.cv.notify()
            return

    def run(self):
        while True:
            with self.cv:
                self.cv.wait_for(lambda:self.closed or self.pending is not None)
                if self.closed: return
                m,d,ci,arrival,assist=self.pending; self.pending=None
            if time.monotonic()-arrival>.25:
                with self.cv: self.dropped+=1
                continue
            try:
                begin=time.monotonic()
                rgb=rgb_image(m); z=decode_depth(d); k,dist=calibration(d,ci)
                quality=depth_quality(z)
                regions,groups,pure=estimate(z,rgb,k,dist,self.up,self.stride,assist) if self.up is not None else ([],[],0)
                r=dict(rgb=rgb,z=z,regions=regions,groups=groups,pure=pure,quality=quality,
                    stamp=stamp(m),arrival=arrival,ms=(time.monotonic()-begin)*1000,
                    skew=(stamp(d)-stamp(m))/1e6,info_skew=(stamp(ci)-stamp(m))/1e6,assist=assist)
                with self.cv:
                    if time.monotonic()-arrival>.25: self.dropped+=1; continue
                    self.latest=r; self.done+=1; self.error=''
            except Exception as e:
                with self.cv:
                    self.errors+=1; self.error=str(e); self.latest=None

    def snapshot(self):
        with self.cv:
            return self.raw,self.latest,self.received,self.done,self.dropped,self.errors,self.error,self.assist

    def toggle(self):
        with self.cv: self.assist=not self.assist

    def close(self):
        with self.cv: self.closed=True; self.pending=None; self.cv.notify_all()
        self.worker.join()


def resize(img):
    return cv2.resize(img,(W,H),interpolation=cv2.INTER_AREA)


def line(img,text,y=22,col=(235,235,235)):
    cv2.rectangle(img,(0,y-20),(img.shape[1],y+5),(18,24,32),-1)
    cv2.putText(img,text,(8,y),cv2.FONT_HERSHEY_SIMPLEX,.49,col,1,cv2.LINE_AA)


def annotate(r,depth=False):
    img=resize(geo.preview(r['z'],[],[]) if depth else r['rgb'])
    h,w=r['z'].shape
    def box(b):
        x,y,x1,y1=b
        return (int(x*W/w),int(y*H/h)),(int(x1*W/w),int(y1*H/h))
    names={'TOP_SIZE_ONLY':'TOP?','BASE_SIZE_ONLY':'BASE?','TWO_BASE_HYPOTHESIS':'2BASE?',
           'PARTIAL_BASE':'BASE INF','PARTIAL_TWO_BASE':'2BASE INF'}
    for p in r['regions']:
        kind=p['hypothesis']
        if kind not in GOOD: continue
        a,b=box(p['bbox_xyxy']); col=(0,220,255) if kind=='TOP_SIZE_ONLY' else (80,90,255)
        cv2.rectangle(img,a,b,col,2,cv2.LINE_AA)
        label=f"{names[kind]} {p['width_m']*1000:.0f}x{p['height_m']*1000:.0f}"
        if p.get('source')=='RGB_ROI': label+=' RGB'
        cv2.putText(img,label,(a[0],max(36,a[1]-5)),cv2.FONT_HERSHEY_SIMPLEX,.40,col,1,cv2.LINE_AA)
    for i,g in enumerate(r['groups']):
        a,b=box(g['bbox_xyxy']); a=(max(0,a[0]-5),max(0,a[1]-5)); b=(min(W-1,b[0]+5),min(H-1,b[1]+5))
        col=(255,220,45)
        for dx in (-1,1):
            for dy in (-1,1):
                q=(a[0] if dx==1 else b[0],a[1] if dy==1 else b[1])
                for ex,ey in ((dx,0),(0,dy)):
                    if g['inferred']:
                        for t in (0,6,12): cv2.line(img,(q[0]+ex*t,q[1]+ey*t),(q[0]+ex*(t+3),q[1]+ey*(t+3)),col,2)
                    else: cv2.line(img,q,(q[0]+ex*16,q[1]+ey*16),col,2)
        cv2.putText(img,f"T{i+1} {g['layers']}/3"+(" INF" if g['inferred'] else " CAND"),
                    (a[0],min(H-6,b[1]+16)),cv2.FONT_HERSHEY_SIMPLEX,.48,col,2,cv2.LINE_AA)
    line(img,'B54 '+('DEPTH' if depth else 'RGB + GEOMETRY')+' | candidate only')
    return img


def panel(r,age,rates,dropped,errors,error,gravity,assist,dual):
    path=chinese_font_path()
    if path:
        from PIL import Image as PILImage, ImageDraw
        p=PILImage.new('RGB',(480,720),'#101923'); draw=ImageDraw.Draw(p)
        def txt(x,y,s,size=16,c='#EAF1F7'):
            f=_font(path,size)
            while s and draw.textlength(s,font=f)>468-x: s=s[:-1]
            draw.text((x,y),s,font=f,fill=c,anchor='lt')
        def card(y,h): draw.rounded_rectangle((12,y,468,y+h),radius=8,fill='#1A2735')
        txt(16,13,'MEIC · B54 实时视觉',24)
        txt(16,46,'只读诊断 · 上下画面独立时间戳',14,'#A6B7C9')
        card(75,100)
        txt(24,85,'实时性能',18,'#66D4DE')
        txt(24,114,f'RGB {rates[0]:.1f}  几何 {rates[1]:.1f}  显示 {rates[2]:.1f} FPS')
        txt(24,143,f'覆盖/过期 {dropped}  错误 {errors}',14,'#A6B7C9')
        card(187,154)
        txt(24,198,'同步与深度',18,'#66D4DE')
        txt(24,228,{'VECTOR':'外部重力向量（未验证）','ASSUMED_LEVEL':'假定相机水平（未标定）','NONE':'缺重力，仅深度质量'}[gravity],15,'#FFD071')
        if r:
            txt(24,257,f'有效深度 {r["quality"]["valid_fraction"]*100:.1f}%  计算 {r["ms"]:.1f} ms')
            txt(24,283,f'帧龄 {age:.0f} ms  D {r["skew"]:.1f} / K {r["info_skew"]:.1f} ms')
            txt(24,310,'RGB辅助 '+('开' if assist else '关')+' · '+('当前帧' if age<=250 else '已过期'),15,'#78DCA3' if age<=250 else '#FFD071')
        else: txt(24,263,'等待同步 RGB-D' if not error else '几何处理异常',18,'#FFD071')
        if error: txt(24,288,error,12,'#FF8181')
        card(354,302)
        txt(24,366,'物料与整塔候选',18,'#66D4DE')
        if r and age<=250:
            pp=[q for q in r['regions'] if q['hypothesis'] in GOOD]
            txt(24,397,f'尺寸 {len(pp)}  纯深度 {r["pure"]}  整塔 {len(r["groups"])}')
            txt(24,423,f'未知/拒绝 {len(r["regions"])-len(pp)}',14,'#A6B7C9')
            names={'TOP_SIZE_ONLY':'200塔顶候选','BASE_SIZE_ONLY':'350塔基候选','TWO_BASE_HYPOTHESIS':'双层推断','PARTIAL_BASE':'裁剪塔基','PARTIAL_TWO_BASE':'裁剪双层'}
            for i,q in enumerate(pp[:5]):
                txt(24,450+i*23,f'{names[q["hypothesis"]]} {q["width_m"]*1000:.0f}×{q["height_m"]*1000:.0f} mm '+('RGB辅助' if q.get('source')=='RGB_ROI' else '深度'),14)
            if not pp: txt(24,450,'当前没有符合尺寸的候选',16,'#FFD071')
            for i,g in enumerate(r['groups'][:2]):
                txt(24,577+i*23,f'塔{i+1}：{g["layers"]}/3 层 '+('含推断' if g['inferred'] else '候选'),16,'#66D4DE')
        else: txt(24,410,'无当前有效几何结果',16,'#FFD071')
        txt(16,666,'D：深度/RGB  B：旧几何对照  R：RGB辅助',13,'#A6B7C9')
        txt(16,688,'青色：整塔  黄：塔顶  Q/Esc：退出',13,'#A6B7C9')
        return np.asarray(p)[:,:,::-1].copy()
    img=np.full((720,480,3),(35,25,16),np.uint8)
    rows=['MEIC B54 LIVE - READ ONLY',f'RGB {rates[0]:.1f} GEO {rates[1]:.1f} GUI {rates[2]:.1f} FPS',
          f'Gravity: {gravity}',f'Dropped {dropped} Errors {errors}',f'RGB assist {assist}']
    if r: rows += [f'Valid depth {r["quality"]["valid_fraction"]*100:.1f}%',f'Age {age:.0f} ms Compute {r["ms"]:.1f} ms',
                   f'Size {sum(q["hypothesis"] in GOOD for q in r["regions"])} pure {r["pure"]} towers {len(r["groups"])}']
    if error: rows.append(error[:55])
    rows+=['D: depth/RGB B: B53 comparison R: RGB assist','Q/Esc: exit']
    for i,s in enumerate(rows): cv2.putText(img,s,(12,30+i*32),cv2.FONT_HERSHEY_SIMPLEX,.48,(220,230,240),1,cv2.LINE_AA)
    return img


def main():
    cv2.setNumThreads(1)
    rclpy.init(args=[])
    node=Live(); ex=SingleThreadedExecutor(); ex.add_node(node)
    def spin():
        try: ex.spin()
        except ExternalShutdownException: pass
    t=threading.Thread(target=spin,daemon=True); t.start()
    mailbox=None
    if len(sys.argv)>1 and sys.argv[1]:
        from b53_shm_view import Mailbox
        mailbox=Mailbox(sys.argv[1])
    cv2.namedWindow(WINDOW,cv2.WINDOW_NORMAL); cv2.resizeWindow(WINDOW,1120,720)
    blank=np.zeros((H,W,3),np.uint8)
    raw=blank.copy(); old=None; old_at=0.; previous_raw=None; previous_geo=None
    lower=blank.copy(); side=None; depth=False; comparison=False
    last=time.monotonic(); old_counts=(0,0,0); draws=0; rates=(0.,0.,0.); next_panel=0.; seen=False
    print('[B54] Live RGB-D ready. D depth/RGB, B B53, R RGB assist, Q exit.',flush=True)
    try:
        while rclpy.ok():
            begin=time.monotonic()
            rawmsg,r,n,done,dropped,errors,error,assist=node.snapshot()
            if rawmsg and rawmsg[0] is not previous_raw:
                previous_raw=rawmsg[0]
                try: raw=resize(rgb_image(previous_raw))
                except ValueError: raw=blank.copy()
            if mailbox:
                f=mailbox.read()
                if f:
                    old=f[0]; old_at=time.monotonic()
            upper=raw.copy()
            if old is not None and begin-old_at<=.25 and old.shape[0]>=720:
                upper=old[:360].copy()
                line(upper,'B53 YOLO | separate acquisition')
            else:
                line(upper,'LIVE RGB' if rawmsg and begin-rawmsg[1]<.25 else 'WAIT RGB / STALE')
            age=(begin-r['arrival'])*1000 if r else float('inf')
            if comparison and old is not None and begin-old_at<=.25 and old.shape[0]>=720:
                bottom=old[360:720].copy(); line(bottom,'B53 old geometry | comparison')
            elif r is not None and age<=250:
                if r is not previous_geo:
                    lower=annotate(r,depth); previous_geo=r
                bottom=lower
            else:
                bottom=blank.copy(); line(bottom,'B54 WAIT RGB-D / STALE',col=(0,180,255))
            if begin-last>=1:
                dt=begin-last; rates=((n-old_counts[0])/dt,(done-old_counts[1])/dt,(draws-old_counts[2])/dt)
                last=begin; old_counts=(n,done,draws)
            if side is None or begin>=next_panel:
                side=panel(r,age,rates,dropped,errors,error,node.gravity,assist,mailbox is not None)
                next_panel=begin+.2
            cv2.imshow(WINDOW,np.hstack((np.vstack((upper,bottom)),side))); draws+=1
            key=cv2.waitKey(1)&255
            if key in (27,ord('q')): break
            if key==ord('d'): depth=not depth; previous_geo=None; comparison=False
            if key==ord('b') and mailbox: comparison=not comparison
            if key==ord('r'): node.toggle(); next_panel=0.
            try:
                visible=cv2.getWindowProperty(WINDOW,cv2.WND_PROP_VISIBLE)
                if seen and visible<1: break
                seen=seen or visible>=1
            except cv2.error:
                if seen: break
            time.sleep(max(0.,1/30-(time.monotonic()-begin)))
    except KeyboardInterrupt: pass
    finally:
        ex.shutdown(); t.join(timeout=2); node.close()
        if mailbox: mailbox.close()
        cv2.destroyAllWindows(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()

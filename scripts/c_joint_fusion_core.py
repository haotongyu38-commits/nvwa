"""Bounded acquisition-time fusion, pure Python, no ROS or image allocations."""
from collections import Counter, deque
from bisect import bisect_left
import math

MS=1_000_000
def finite(v): return all(math.isfinite(x) for x in v)
def norm(v): return math.sqrt(sum(x*x for x in v))
def unit(q):
    n=norm(q)
    if len(q)!=4 or not finite(q) or abs(n-1)>.01: raise ValueError("invalid quaternion")
    return tuple(x/n for x in q)
def mul(a,b):
    x,y,z,w=a; X,Y,Z,W=b
    return (w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z)
def rotate(q,p):
    x,y,z,w=q
    return mul(mul(q,(*p,0)),(-x,-y,-z,w))[:3]
def slerp(a,b,t):
    dot=sum(x*y for x,y in zip(a,b))
    if dot<0: b=tuple(-x for x in b);dot=-dot
    if dot>.9995:
        q=tuple(x+t*(y-x) for x,y in zip(a,b));return tuple(x/norm(q) for x in q)
    angle=math.acos(min(1.,dot))
    return tuple((math.sin((1-t)*angle)*x+math.sin(t*angle)*y)/math.sin(angle) for x,y in zip(a,b))
def plus(a,b): return tuple(x+y for x,y in zip(a,b))

class Fusion:
    def __init__(self,calibration=None,wait_ms=150,capacity=24):
        if not 1<=wait_ms<=150 or not 1<=capacity<=64: raise ValueError("unbounded queue")
        self.cal=calibration
        self.wait=wait_ms*MS
        self.capacity=capacity
        self.samples=deque(maxlen=64)
        self.pending=deque()
        self.epoch=0
        self.counters=Counter()
        self.health=None
        self.last_rgb=0
        self.last_mode=False
        self.last_odom_arrival=None
        self.last_now=None
        self.spatial=SpatialConsensus()

    def reset(self,reason,arrival=None):
        self.epoch+=1
        self.counters["reset_"+reason]+=1
        self.samples.clear()
        self.health=None
        self.spatial.clear()
        self.last_odom_arrival=None
        out=[self.finish(x,False,reason,x["arrival"] if arrival is None else arrival) for x in self.pending]
        self.pending.clear()
        if self.last_mode:
            self.counters["mode_switches"]+=1;self.last_mode=False
        out.append(dict(kind="invalidate",stamp=None,source_frame=None,reference_frame=None,epoch=self.epoch,valid=False,reason=reason,wait_ms=0.))
        return out

    def health_update(self,stamp,arrival,valid,now):
        out=[]
        if not valid or stamp<=0 or stamp>now+50*MS or now-stamp>300*MS:
            if self.health is not None or self.samples or self.pending: out=self.reset("HEALTH_INVALID",arrival)
            self.health=None
        elif self.health and stamp<self.health[0]:
            out=self.reset("HEALTH_ROLLBACK",arrival)
            self.health=None
        else: self.health=(stamp,arrival)
        return out

    def healthy(self,now,arrival):
        return bool(self.health and 0<=arrival-self.health[1]<=300*MS and -50*MS<=now-self.health[0]<=300*MS)

    def odom(self,stamp,arrival,now,frame,child,p,q):
        out=[]
        try:
            q=unit(q)
            if frame!="camera_init" or child!="body" or stamp<=0 or not finite(p) or len(p)!=3 or not -50*MS<=now-stamp<=250*MS:
                raise ValueError("invalid odom")
        except ValueError:
            return self.reset("INVALID_ODOM",arrival)
        if self.samples:
            prev=self.samples[-1]
            dt=(stamp-prev[0])/1e9
            angle=2*math.acos(min(1.,abs(sum(x*y for x,y in zip(q,prev[2])))))
            if dt<=0 or dt>.18 or arrival-prev[3]>250*MS or norm(tuple(x-y for x,y in zip(p,prev[1])))>.10+5*dt or angle>.15+6.2832*dt:
                out=self.reset("LIO_DISCONTINUITY",arrival)
        self.samples.append((stamp,tuple(p),q,arrival))
        self.last_odom_arrival=arrival
        return out+self.drain(now,arrival)

    def enqueue(self,kind,stamp,frame,arrival,now,targets=()):
        x=dict(kind=kind,stamp=stamp,frame=frame,arrival=arrival,targets=targets,epoch=self.epoch)
        self.counters[kind+"_total"]+=1
        out=[]
        if kind=="rgb":
            if self.last_rgb and stamp<=self.last_rgb: out=self.reset("RGB_ROLLBACK",arrival);x["epoch"]=self.epoch
            self.last_rgb=stamp
        if not self.cal or frame!=self.cal["frame"]: return out+[self.finish(x,False,"EXTRINSIC_UNKNOWN_OR_FRAME",arrival)]
        if stamp<=0 or not 0<=now-stamp<=300*MS: return out+[self.finish(x,False,"CAMERA_TIME_INVALID",arrival)]
        if len(self.pending)>=self.capacity:
            out.append(self.finish(self.pending.popleft(),False,"QUEUE_OVERFLOW",arrival))
        self.pending.append(x)
        return out+self.drain(now,arrival)

    def lookup(self,stamp):
        if len(self.samples)<2:return None
        a=list(self.samples)
        i=bisect_left([x[0] for x in a],stamp)
        if i>=len(a): return None
        hi=a[i]
        if hi[0]==stamp: lo=hi
        elif i: lo=a[i-1]
        else: return None
        gap=hi[0]-lo[0]
        if gap>180*MS: return None
        t=(stamp-lo[0])/gap if gap else 0.
        p=tuple(x+t*(y-x) for x,y in zip(lo[1],hi[1]))
        q=slerp(lo[2],hi[2],t)
        return plus(p,rotate(q,self.cal["t"])),mul(q,self.cal["q"]),gap/MS

    def finish(self,x,ok,reason,arrival,pose=None):
        kind=x["kind"];self.counters[kind+"_"+("valid" if ok else "invalid")]+=1
        self.counters[kind+"_reason_"+reason]+=1
        if kind=="rgb" and ok!=self.last_mode:
            self.counters["mode_switches"]+=1;self.last_mode=ok
        result=dict(kind=kind,stamp=x["stamp"],source_frame=x["frame"],reference_frame="camera_init" if ok else None,epoch=x["epoch"],valid=ok,reason=reason,wait_ms=max(0.,(arrival-x["arrival"])/MS))
        if ok:
            p,q,gap=pose
            targets=[dict(track_id=k,center_m=plus(p,rotate(q,center))) for k,center in x["targets"]]
            if kind=="spatial":
                for target in targets:
                    target["spatial_consensus"]=self.spatial.observe(target["track_id"],x["stamp"],target["center_m"])
            result.update(position_m=p,quaternion_xyzw=q,bracket_ms=gap,targets=targets)
        return result

    def drain(self,now,arrival):
        if self.last_now is not None and now<self.last_now:
            self.last_now=now
            return self.reset("ROS_CLOCK_ROLLBACK",arrival)
        self.last_now=now
        if self.last_odom_arrival is not None and arrival-self.last_odom_arrival>250*MS:
            return self.reset("LIO_TIMEOUT",arrival)
        if self.health and not self.healthy(now,arrival):
            self.health=None
            return self.reset("HEALTH_TIMEOUT",arrival)
        out=[];waiting=deque()
        while self.pending:
            x=self.pending.popleft()
            elapsed=arrival-x["arrival"]
            if elapsed>self.wait or now-x["stamp"]>300*MS:
                out.append(self.finish(x,False,"NO_BRACKET" if self.healthy(now,arrival) else "HEALTH_UNAVAILABLE",arrival))
            elif self.healthy(now,arrival):
                pose=self.lookup(x["stamp"])
                if pose is not None:
                    out.append(self.finish(x,True,"IMMEDIATE" if elapsed==0 else "WAITED",arrival,pose))
                else: waiting.append(x)
            else: waiting.append(x)
        self.pending=waiting
        return out

class SpatialConsensus:
    """Bounded stationary-candidate diagnostics; never feeds local vision or predicts missing targets."""
    def __init__(self):self.tracks={}
    def clear(self):self.tracks.clear()
    def observe(self,key,stamp,p):
        self.tracks={k:v for k,v in self.tracks.items() if 0<=stamp-v[-1][0]<=300*MS}
        if len(self.tracks)>=64 and key not in self.tracks:
            del self.tracks[min(self.tracks,key=lambda k:self.tracks[k][-1][0])]
        history=self.tracks.setdefault(key,deque(maxlen=8))
        if history and (stamp<=history[-1][0] or norm(tuple(a-b for a,b in zip(p,history[-1][1])))>.10):
            history.clear()
        history.append((stamp,p))
        mean=tuple(sum(v[1][i] for v in history)/len(history) for i in range(3))
        rms=math.sqrt(sum(sum((v[1][i]-mean[i])**2 for i in range(3)) for v in history)/len(history))
        return dict(samples=len(history),mean_m=mean,rms_m=rms,stationary_candidate=len(history)>=3 and rms<=.03,physical_fixed_target_verified=False)

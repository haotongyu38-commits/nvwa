"""Eight site tower reference state with hysteretic semantic updates."""
from dataclasses import dataclass

@dataclass(frozen=True)
class TowerObservation:
    tower_id:int
    stamp:float
    layers:tuple
    top_orientation:str
    confidence:float

class TowerRegistry:
    def __init__(self,required_frames=3,min_confidence=.8):
        self.reference={}
        self.latest={}
        self.pending={}
        self.version={}
        self.required_frames=required_frames
        self.min_confidence=min_confidence

    def finish(self,o):
        self.reference[o.tower_id]=o
        self.latest[o.tower_id]=o
        self.version[o.tower_id]=self.version.get(o.tower_id,0)+1
        self.pending.pop(o.tower_id,None)

    def observe(self,o):
        old=self.reference.get(o.tower_id)
        if old is None or o.confidence<self.min_confidence:return None
        prev=self.latest.get(o.tower_id)
        if prev is not None and o.stamp<=prev.stamp:return None
        self.latest[o.tower_id]=o
        reason=("STRUCTURE_CHANGED" if o.layers!=old.layers else
                "TOP_FLIPPED" if o.top_orientation!=old.top_orientation else None)
        if reason is None:
            self.pending.pop(o.tower_id,None)
            return None
        kind,count=self.pending.get(o.tower_id,(None,0))
        count=count+1 if kind==reason else 1
        if count<self.required_frames:
            self.pending[o.tower_id]=(reason,count)
            return None
        self.pending.pop(o.tower_id,None)
        self.version[o.tower_id]+=1
        return dict(tower_id=o.tower_id,type=reason,version=self.version[o.tower_id])

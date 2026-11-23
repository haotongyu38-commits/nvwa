"""Persistent site/tower identity, semantic confirmation and change events.

Perception observes tower state; it never marks a mechanical operation successful.
Reference states are only registered after a verified completed operation.
"""
from __future__ import annotations
from dataclasses import dataclass
from math import dist

@dataclass(frozen=True)
class TowerObservation:
    tower_id: int
    stamp: float
    layers: tuple
    top_orientation: str
    confidence: float
    pose_xyyaw: tuple | None = None

class TowerRegistry:
    def __init__(self, required_frames=3, min_confidence=.8, move_threshold_m=.05):
        if required_frames<1: raise ValueError("confirmations")
        self.reference={}
        self.latest={}
        self.pending={}
        self.latched={}
        self.version={}
        self.required_frames=required_frames
        self.min_confidence=min_confidence
        self.move_threshold_m=move_threshold_m

    def finish(self,o):
        """Call only once a human/BT verifies placement success."""
        self.reference[o.tower_id]=o
        self.latest[o.tower_id]=o
        self.version[o.tower_id]=self.version.get(o.tower_id,0)+1
        self.pending.pop(o.tower_id,None)
        self.latched.pop(o.tower_id,None)

    def observe(self,o):
        old=self.reference.get(o.tower_id)
        if old is None or not 0 <= o.confidence <= 1 or o.confidence < self.min_confidence:
            return None
        prev=self.latest.get(o.tower_id)
        if prev is not None and o.stamp<=prev.stamp:
            return None
        self.latest[o.tower_id]=o
        reason=("STRUCTURE_CHANGED" if o.layers!=old.layers else
                "TOP_FLIPPED" if o.top_orientation!=old.top_orientation else None)
        if reason is None and o.pose_xyyaw is not None and old.pose_xyyaw is not None:
            if dist(o.pose_xyyaw[:2],old.pose_xyyaw[:2]) > self.move_threshold_m:
                reason="TOWER_MOVED"
        if reason is None:
            self.pending.pop(o.tower_id,None)
            self.latched.pop(o.tower_id,None)
            return None
        if self.latched.get(o.tower_id)==reason:
            return None  # avoid event storm for a persistent change
        kind,count=self.pending.get(o.tower_id,(None,0))
        count=count+1 if kind==reason else 1
        if count<self.required_frames:
            self.pending[o.tower_id]=(reason,count)
            return None
        self.pending.pop(o.tower_id,None)
        self.latched[o.tower_id]=reason
        self.version[o.tower_id]+=1
        return dict(tower_id=o.tower_id,type=reason,version=self.version[o.tower_id],stamp=o.stamp)

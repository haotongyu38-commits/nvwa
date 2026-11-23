"""Deterministic mission interruption. ROS adapters must verify CANCEL + ZERO/HOLD.

Only mission checkpoints are resumable. Old Nav2 goals and velocities are discarded.
"""
from __future__ import annotations
from dataclasses import dataclass
from collections import deque

@dataclass(frozen=True)
class Checkpoint:
    task:str
    target_id:int
    world_version:int

class InterruptManager:
    def __init__(self):
        self.mode="IDLE"
        self.task=None
        self.saved=None
        self.events=deque()
        self.seen=set()

    def start(self,task):
        if self.mode not in ("IDLE","READY"):
            raise RuntimeError("task already active")
        self.task=task
        self.mode="RUNNING"

    def event(self,event_id,tower_id):
        if event_id in self.seen:return False
        self.seen.add(event_id)
        self.events.append((event_id,tower_id))
        if self.mode=="RUNNING":
            self.mode="CANCEL_PENDING"
        return True

    def cancelled_and_stopped(self):
        """Call only after async cancellation AND safe-stop are confirmed by adapter."""
        if self.mode!="CANCEL_PENDING":
            raise RuntimeError("not cancellation-confirmed")
        self.saved=self.task
        _,target=self.events.popleft()
        self.task=Checkpoint("repair_tower",target,0)
        self.mode="REPAIR"

    def repair_verified(self,current_world_version):
        if self.mode!="REPAIR":
            raise RuntimeError("repair not active")
        if self.events:
            # Process pending confirmed changes before resuming original task.
            _,target=self.events.popleft()
            self.task=Checkpoint("repair_tower",target,current_world_version)
            return
        self.mode="READY"
        if self.saved is not None:
            self.task=Checkpoint(
                self.saved.task,self.saved.target_id,current_world_version)
            self.saved=None
            self.mode="RUNNING"
        else:
            self.task=None
            self.mode="IDLE"

    def repair_failed(self,reason):
        """Fail closed: never silently resume an invalid original target."""
        if self.mode!="REPAIR":
            raise RuntimeError("repair not active")
        self.mode="FAULT"
        self.failure_reason=str(reason)
        self.task=None

    def reset_after_fault(self):
        """Only external safety owner calls after full validation."""
        if self.mode!="FAULT":raise RuntimeError("not faulted")
        self.saved=None
        self.events.clear()
        self.mode="IDLE"

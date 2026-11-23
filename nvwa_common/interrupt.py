"""Safe mission checkpoint mechanism; physical cancel/zero MUST be acknowledged by ROS adapters."""
from dataclasses import dataclass
from collections import deque

@dataclass(frozen=True)
class Checkpoint:
    task:str
    target_id:int
    world_version:int

class InterruptManager:
    def __init__(self):
        self.mode="IDLE";self.task=None;self.saved=None;self.events=deque();self.seen=set()

    def start(self,task):
        if self.mode not in ("IDLE","READY"): raise RuntimeError("busy")
        self.task=task;self.mode="RUNNING"

    def event(self,event_id,tower_id):
        if event_id in self.seen:return False
        self.seen.add(event_id)
        self.events.append((event_id,tower_id))
        if self.mode=="RUNNING": self.mode="CANCEL_PENDING"
        return True

    def cancelled_and_stopped(self):
        if self.mode!="CANCEL_PENDING":raise RuntimeError("not cancelled")
        self.saved=self.task
        _,target=self.events.popleft()
        self.task=Checkpoint("repair_tower",target,0)
        self.mode="REPAIR"

    def repair_verified(self,current_world_version):
        if self.mode!="REPAIR":raise RuntimeError("not repairing")
        self.mode="READY"
        if self.saved:
            self.task=Checkpoint(self.saved.task,self.saved.target_id,current_world_version)
            self.saved=None
            self.mode="RUNNING"
        # Replan from current pose. Do not revive old velocities.

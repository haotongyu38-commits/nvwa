"""Bounded acquisition-based statistics; no ROS dependency."""
import math
from collections import deque


def summary(values):
    v = sorted(x for x in values if math.isfinite(x))
    if not v:
        return None
    return {"count": len(v), "p50": v[(len(v)-1)//2],
            "p95": v[math.ceil(.95*len(v))-1], "max": v[-1]}


class StreamStats:
    def __init__(self, limit=20000):
        self.limit = limit
        self.samples = deque(maxlen=limit)
        self.keys = set()
        self.messages = self.duplicates = self.bad_stamp = self.evicted = 0

    def add(self, frame, stamp_ns, ros_ns, steady):
        self.messages += 1
        if not frame or stamp_ns <= 0 or ros_ns < stamp_ns:
            self.bad_stamp += 1
            return False
        key = (frame, stamp_ns)
        if key in self.keys:
            self.duplicates += 1
            return False
        if len(self.samples) == self.limit:
            old = self.samples.popleft()
            self.keys.remove(old[0])
            self.evicted += 1
        self.keys.add(key)
        self.samples.append((key, steady, (ros_ns-stamp_ns)/1e6))
        return True

    def report(self, elapsed):
        return {"messages": self.messages, "retained_unique_acquisitions": len(self.samples),
                "unique_acquisitions": len(self.samples)+self.evicted,
                "duplicate_acquisition_messages": self.duplicates,
                "invalid_or_future_stamp_messages": self.bad_stamp,
                "unique_acquisitions_per_s": (len(self.samples)+self.evicted)/elapsed,
                "first_output_age_ms_retained": summary([s[2] for s in self.samples]),
                "evicted_samples": self.evicted}

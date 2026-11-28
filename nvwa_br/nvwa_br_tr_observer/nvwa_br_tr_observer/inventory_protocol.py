"""Read-only TR inventory label protocol. No command or actuator semantics."""
import math
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple


TAG_FAMILY = "tag36h11"
INVENTORY_ID_BASE = 100
INVENTORY_ID_LAST = 163
TR_ITEM_CAPACITY = 3
MAX_ROS_STAMP_NS = 2_147_483_647_999_999_999


def decode_inventory_id(tag_id: int) -> Tuple[int, int, int]:
    """Decode one tag36h11 inventory label into (red, blue, top) counts."""
    if isinstance(tag_id, bool) or not isinstance(tag_id, int):
        raise ValueError("TAG_ID_NOT_INTEGER")
    if not INVENTORY_ID_BASE <= tag_id <= INVENTORY_ID_LAST:
        raise ValueError("TAG_ID_OUT_OF_RANGE")
    value = tag_id - INVENTORY_ID_BASE
    red, blue, top = value // 16, (value // 4) % 4, value % 4
    if red + blue + top > TR_ITEM_CAPACITY:
        raise ValueError("INVENTORY_CAPACITY_EXCEEDED")
    return red, blue, top


def encode_inventory_id(red: int, blue: int, top: int) -> int:
    counts = (red, blue, top)
    if any(isinstance(v, bool) or not isinstance(v, int) or not 0 <= v <= 3
           for v in counts):
        raise ValueError("COUNT_OUT_OF_RANGE")
    if sum(counts) > TR_ITEM_CAPACITY:
        raise ValueError("INVENTORY_CAPACITY_EXCEEDED")
    return INVENTORY_ID_BASE + 16 * red + 4 * blue + top


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _valid_quad(corners: Any, width: int, height: int,
                min_edge_px: float, min_area_px: float) -> bool:
    if not isinstance(corners, list) or len(corners) != 4:
        return False
    points = []
    for point in corners:
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            return False
        x, y = point
        if (isinstance(x, bool) or isinstance(y, bool)
                or not isinstance(x, (int, float)) or not isinstance(y, (int, float))):
            return False
        # Bound before float conversion: huge JSON integers cannot overflow.
        if not (1 <= x < width - 1 and 1 <= y < height - 1):
            return False
        points.append((float(x), float(y)))
    crosses = []
    for i in range(4):
        a, b, c = points[i], points[(i + 1) % 4], points[(i + 2) % 4]
        cross = ((b[0] - a[0]) * (c[1] - b[1])
                 - (b[1] - a[1]) * (c[0] - b[0]))
        if abs(cross) < 1e-6:
            return False
        crosses.append(cross)
        dx, dy = b[0] - a[0], b[1] - a[1]
        if (dx * dx + dy * dy) ** .5 < min_edge_px:
            return False
    if not (all(v > 0 for v in crosses) or all(v < 0 for v in crosses)):
        return False
    area = abs(sum(points[i][0] * points[(i + 1) % 4][1]
                   - points[(i + 1) % 4][0] * points[i][1]
                   for i in range(4))) * .5
    return area >= min_area_px


@dataclass(frozen=True)
class InventoryState:
    stamp_ns: int = 0
    camera_id: str = ""
    frame_id: str = ""
    tag_family: str = TAG_FAMILY
    tag_id: int = 0
    red_count: int = 0
    blue_count: int = 0
    top_count: int = 0
    total_count: int = 0
    confirmations: int = 0
    valid: bool = False
    reason: str = "NO_DATA"


class InventoryConsensus:
    """Require stable repeated visual labels; claims remain physically unverified."""

    def __init__(self, camera_id: str, frame_id: str, width: int, height: int,
                 *, tag_family: str = TAG_FAMILY, ttl_ms: int = 300,
                 min_frames: int = 3, min_span_ms: int = 100,
                 max_gap_ms: int = 180, min_edge_px: float = 12.,
                 min_area_px: float = 144.):
        if (not camera_id or not frame_id or not 3 <= width <= 8192
                or not 3 <= height <= 8192
                or tag_family != TAG_FAMILY or ttl_ms <= 0 or min_frames < 2
                or min_span_ms <= 0 or max_gap_ms <= 0 or max_gap_ms >= ttl_ms
                or min_span_ms >= ttl_ms or not math.isfinite(min_edge_px)
                or not math.isfinite(min_area_px) or min_edge_px <= 0 or min_area_px <= 0):
            raise ValueError("INVALID_INVENTORY_OBSERVER_CONFIG")
        self.camera_id, self.frame_id = camera_id, frame_id
        self.width, self.height, self.tag_family = width, height, tag_family
        self.ttl_ns = ttl_ms * 1_000_000
        self.min_frames = min_frames
        self.min_span_ns = min_span_ms * 1_000_000
        self.max_gap_ns = max_gap_ms * 1_000_000
        self.min_edge_px, self.min_area_px = min_edge_px, min_area_px
        self.last_stamp_ns = 0
        self.waiting_stamp_ns = 0
        self.last_seen_ns = 0
        self.pending_key: Optional[Tuple[str, str, str, int]] = None
        self.pending_count = 0
        self.first_stamp_ns = 0
        self.state = InventoryState(tag_family=tag_family)

    def _clear(self) -> None:
        self.pending_key = None
        self.pending_count = 0
        self.first_stamp_ns = 0
        self.last_seen_ns = 0
        self.waiting_stamp_ns = 0

    def reject(self, reason: str, stamp_ns: int = 0) -> InventoryState:
        # Invalidation retires any pending acquisition without trusting a future stamp.
        self.last_stamp_ns = max(self.last_stamp_ns, self.waiting_stamp_ns)
        if _is_int(stamp_ns) and self.last_stamp_ns < stamp_ns <= MAX_ROS_STAMP_NS:
            self.last_stamp_ns = stamp_ns
        self._clear()
        self.state = InventoryState(
            stamp_ns=stamp_ns if _is_int(stamp_ns) and 0 < stamp_ns <= MAX_ROS_STAMP_NS else 0,
            camera_id=self.camera_id, frame_id=self.frame_id,
            tag_family=self.tag_family, reason=reason)
        return self.state

    def observe(self, payload: Dict[str, Any], now_ns: int) -> InventoryState:
        if not _is_int(now_ns) or now_ns <= 0 or not isinstance(payload, dict):
            return self.reject("INVALID_CLOCK_OR_PAYLOAD")
        stamp = payload.get("stamp_ns")
        if not _is_int(stamp) or not 0 < stamp <= MAX_ROS_STAMP_NS:
            return self.reject("INVALID_STAMP")
        if now_ns < stamp:
            # A malformed future frame must not advance the replay barrier.
            return self.reject("STALE_OR_FUTURE_FRAME")
        if stamp <= self.last_stamp_ns or stamp < self.waiting_stamp_ns:
            return self.reject("REPLAY_OR_CLOCK_RESET", max(stamp, self.waiting_stamp_ns))
        if now_ns - stamp >= self.ttl_ns:
            return self.reject("STALE_OR_FUTURE_FRAME", stamp)
        if payload.get("diagnostic_only") is not True:
            return self.reject("NOT_DIAGNOSTIC_SOURCE", stamp)
        if payload.get("camera_id") != self.camera_id:
            return self.reject("WRONG_CAMERA", stamp)
        if payload.get("frame_id") != self.frame_id:
            return self.reject("WRONG_OPTICAL_FRAME", stamp)
        if payload.get("image_width") != self.width or payload.get("image_height") != self.height:
            return self.reject("IMAGE_GRID_MISMATCH", stamp)
        if payload.get("reason") == "WAITING_EXACT_CAMERA_INFO":
            # A provisional status is not a completed acquisition. Do not
            # count it or reject the eventual final record at this stamp.
            if self.waiting_stamp_ns and self.waiting_stamp_ns != stamp:
                self._clear()  # previous acquisition never completed
            self.waiting_stamp_ns = stamp
            self.state = InventoryState(stamp_ns=stamp, camera_id=self.camera_id,
                                        frame_id=self.frame_id, tag_family=self.tag_family,
                                        reason="WAITING_EXACT_CAMERA_INFO")
            return self.state
        if self.waiting_stamp_ns and stamp != self.waiting_stamp_ns:
            self._clear()
        self.waiting_stamp_ns = 0
        self.last_stamp_ns = stamp
        if payload.get("reason") != "NATIVE_PIXEL_DIAGNOSTIC":
            return self.reject("NO_UNIQUE_TAG", stamp)
        if payload.get("duplicates") != []:
            return self.reject("DUPLICATE_TAG", stamp)
        records = payload.get("records")
        if not isinstance(records, list) or len(records) != 1:
            return self.reject("AMBIGUOUS_INVENTORY_TAG", stamp)
        record = records[0]
        if not isinstance(record, dict) or record.get("family") != self.tag_family:
            return self.reject("WRONG_TAG_FAMILY", stamp)
        tag_id = record.get("id")
        try:
            red, blue, top = decode_inventory_id(tag_id)
        except ValueError as exc:
            return self.reject(str(exc), stamp)
        if not _valid_quad(record.get("corners"), self.width, self.height,
                           self.min_edge_px, self.min_area_px):
            return self.reject("INVALID_OR_TOO_SMALL_QUAD", stamp)

        key = (self.camera_id, self.frame_id, self.tag_family, tag_id)
        if (key != self.pending_key or self.last_seen_ns == 0
                or stamp - self.last_seen_ns > self.max_gap_ns):
            self.pending_key = key
            self.pending_count = 1
            self.first_stamp_ns = stamp
        else:
            self.pending_count += 1
        self.last_seen_ns = stamp
        valid = (self.pending_count >= self.min_frames
                 and stamp - self.first_stamp_ns >= self.min_span_ns)
        self.state = InventoryState(
            stamp_ns=stamp, camera_id=self.camera_id, frame_id=self.frame_id,
            tag_family=self.tag_family, tag_id=tag_id,
            red_count=red if valid else 0, blue_count=blue if valid else 0,
            top_count=top if valid else 0,
            total_count=(red + blue + top) if valid else 0,
            confirmations=min(self.pending_count, 255), valid=valid,
            reason="STABLE_INVENTORY_LABEL" if valid else "UNCONFIRMED")
        return self.state

    def current(self, now_ns: int) -> InventoryState:
        if not _is_int(now_ns) or now_ns <= 0:
            return self.reject("INVALID_CLOCK")
        if max(self.last_stamp_ns, self.waiting_stamp_ns) > now_ns:
            return self.reject("CLOCK_REVERSED")
        if self.waiting_stamp_ns and now_ns - self.waiting_stamp_ns >= self.ttl_ns:
            return self.reject("CAMERA_INFO_TIMEOUT", self.waiting_stamp_ns)
        if not self.waiting_stamp_ns and self.last_seen_ns and now_ns - self.last_seen_ns >= self.ttl_ns:
            return self.reject("EXPIRED", self.last_seen_ns)
        return self.state

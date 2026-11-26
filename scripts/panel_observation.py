"""Read-only same-acquisition panel association. No ID/color command mapping.

The caller must establish that both inputs are from the identical camera pixel
grid (including resize/rectify). The result is a diagnostic visual candidate,
not evidence of legal task selection, reachability, identity or action permission.
"""
import math


def associate(tag, led, now_ns, ttl_ns=300_000_000):
    def reject(reason):
        return dict(diagnostic_only=True, valid=False, reason=reason)
    try:
        if not tag.get("diagnostic_only") or not led.get("diagnostic_only"):
            return reject("UNREVIEWED_SOURCE")
        stamp = tag["stamp_ns"]
        if (type(stamp) is not int or type(led["stamp_ns"]) is not int
                or stamp <= 0 or not 0 <= now_ns - stamp < ttl_ns):
            return reject("STALE_OR_INVALID_STAMP")
        if stamp != led["stamp_ns"]:
            return reject("ACQUISITION_MISMATCH")
        if not tag["frame_id"] or tag["frame_id"] != led["frame_id"]:
            return reject("FRAME_MISMATCH")
        w, h = tag["image_width"], tag["image_height"]
        if (type(w) is not int or type(h) is not int or min(w, h) < 3
                or (w, h) != (led["image_width"], led["image_height"])):
            return reject("GRID_MISMATCH")
        if tag.get("reason") != "NATIVE_PIXEL_DIAGNOSTIC" or led.get("reason") != "COLOR_CANDIDATES":
            return reject("NO_VALID_INPUT")
        if len(tag["records"]) != 1 or tag.get("duplicates") or len(led["boxes"]) != 1:
            return reject("NON_UNIQUE_PANEL")
        t, l = tag["records"][0], led["boxes"][0]
        if (type(t["id"]) is not int or t["id"] < 0 or not t["family"]
                or not isinstance(l["color"], str) or not l["color"]):
            return reject("INVALID_LABEL")
        x1, y1, x2, y2 = (float(l[k]) for k in ("x1", "y1", "x2", "y2"))
        score = float(l["confidence"])
        if (not all(math.isfinite(v) for v in (x1,y1,x2,y2,score))
                or not 0 <= x1 < x2 < w or not 0 <= y1 < y2 < h
                or not 0 < score <= 1):
            return reject("INVALID_LED_BOX")
        p = t["corners"]
        if len(p) != 4 or any(len(q) != 2 for q in p):
            return reject("INVALID_TAG_QUAD")
        if not all(math.isfinite(v) and (x1 < v < x2 if j == 0 else y1 < v < y2)
                   for q in p for j,v in enumerate(q)):
            return reject("TAG_NOT_INSIDE_LED_RING_BOX")
        # Require the tag to be inside a distinct enclosing box. Do not claim
        # a true ring mask or unique physical identity from rectangles alone.
        tw = max(q[0] for q in p) - min(q[0] for q in p)
        th = max(q[1] for q in p) - min(q[1] for q in p)
        if min(tw, th) < 4 or tw * th >= .9 * (x2-x1) * (y2-y1):
            return reject("DEGENERATE_PANEL_GEOMETRY")
        return dict(diagnostic_only=True, valid=True, reason="PANEL_PIXEL_CANDIDATE",
                    stamp_ns=stamp, frame_id=tag["frame_id"], camera_id=tag["camera_id"],
                    tag_family=t["family"], observed_tag_id=t["id"],
                    observed_color=l["color"], color_confidence=score,
                    image_width=w, image_height=h)
    except (KeyError, TypeError, ValueError, OverflowError):
        return reject("INVALID_INPUT")


def self_test():
    tag = dict(diagnostic_only=True, reason="NATIVE_PIXEL_DIAGNOSTIC",
               stamp_ns=1_000_000_000, frame_id="camera", camera_id="panel_camera",
               image_width=320, image_height=240, duplicates=[],
               records=[dict(id=1, family="tag36h11", corners=[[80,80],[120,80],[120,120],[80,120]])])
    box = dict(x1=60,y1=60,x2=140,y2=140,color="blue",confidence=.92)
    led = dict(diagnostic_only=True, reason="COLOR_CANDIDATES", stamp_ns=tag["stamp_ns"],
               frame_id="camera", image_width=320,image_height=240,boxes=[box])
    now = tag["stamp_ns"] + 1
    assert associate(tag,led,now)["valid"]
    assert associate(tag,led,now)["observed_tag_id"] == 1
    changed = {**tag, "records":[{**tag["records"][0],"id":2}]}
    assert associate(changed,led,now)["observed_tag_id"] == 2
    assert associate(tag,{**led,"stamp_ns":tag["stamp_ns"]+1},now)["reason"] == "ACQUISITION_MISMATCH"
    assert associate(tag,{**led,"frame_id":"other"},now)["reason"] == "FRAME_MISMATCH"
    assert associate(tag,{**led,"image_width":640},now)["reason"] == "GRID_MISMATCH"
    assert associate(tag,led,now+300_000_000)["reason"] == "STALE_OR_INVALID_STAMP"
    assert associate(tag,{**led,"boxes":[]},now)["reason"] == "NON_UNIQUE_PANEL"
    assert associate(tag,{**led,"boxes":[box,box]},now)["reason"] == "NON_UNIQUE_PANEL"
    assert associate({**tag,"duplicates":[1]},led,now)["reason"] == "NON_UNIQUE_PANEL"
    assert associate(tag,{**led,"boxes":[{**box,"x1":90}]},now)["reason"] == "TAG_NOT_INSIDE_LED_RING_BOX"
    assert associate(tag,{**led,"reason":"COLOR_CONFLICT"},now)["reason"] == "NO_VALID_INPUT"
    print("PASS panel association: observed ID change, stamp/frame/grid mismatch, ambiguity and TTL")


if __name__ == "__main__":
    self_test()

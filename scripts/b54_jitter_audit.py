#!/usr/bin/env python3
"""Offline B54 per-acquisition jitter audit. Read a rosbag2 directory.
Only current observed data; never treat ambiguous-chain counts as dropout.
Run with ROS Humble's Python after sourcing /opt/ros/humble/setup.bash.
"""
import argparse
from collections import defaultdict, Counter
import json
import math
import statistics

TOPIC = "/br/diagnostics/b54_jitter"

def vector(s, n):
    try:
        a = tuple(float(x) for x in s.split(","))
        return a if len(a) == n and all(math.isfinite(x) for x in a) else None
    except (AttributeError, ValueError):
        return None

def p95(values):
    if not values:
        return None
    a = sorted(values)
    return a[math.ceil(.95 * len(a))-1]

def std(values):
    return statistics.stdev(values) if len(values) >= 2 else None

def analyze(frames):
    # frames: (stamp_ns, camera, list of (row name, key/value dictionary))
    kp = defaultdict(lambda: {"raw": [], "filtered": [], "raw_delta": [], "filtered_delta": []})
    previous_kp = {}
    centers, previous_towers = [], {}
    attempts = ambiguous = short = amb_frames = eligible_frames = 0
    transitions = changes = present_loss = present_gain = 0
    complete_loss = complete_gain = pair_count = 0
    gaps = duplicate = 0
    previous = None
    modes = set()
    color_frames, color_reasons = [], Counter()
    tower_types, tower_actions = Counter(), Counter()
    held_frames = 0
    for stamp, camera, rows in sorted(frames, key=lambda f:f[0]):
        if not rows or rows[0][0] != "b54/jitter/frame":
            continue
        d = rows[0][1]
        epoch = (camera, d.get("epoch"), d.get("reference_epoch"))
        seq = int(d["sequence"])
        if previous and (epoch, seq) == previous[:2]:
            duplicate += 1
            continue
        contiguous = bool(previous and epoch == previous[0] and
                          0 < stamp - previous[2] <= 120_000_000 and seq == previous[1]+1)
        if previous and not contiguous:
            gaps += 1
        a, b = int(d["assembly_attempts"]), int(d["assembly_ambiguous"])
        attempts += a
        ambiguous += b
        short += int(d["assembly_short"])
        eligible_frames += int(a > 0)
        amb_frames += int(b > 0)
        modes.add(d.get("display_kalman_enabled", "unknown"))
        held_frames += int(d.get("tower_display_held","0")) > 0
        next_kp, next_towers = {}, {}
        for name, row in rows[1:]:
            if name == "b54/jitter/pose":
                for k in range(8):
                    raw = vector(row.get("raw_"+str(k)), 2)
                    filt = vector(row.get("filtered_"+str(k)), 2)
                    if raw is None or filt is None:
                        continue
                    key = epoch + (row["track"], row["class"], k)
                    if key in next_kp:  # ambiguous identity in one acquisition
                        continue
                    next_kp[key] = raw, filt
                    g = kp[key]
                    g["raw"].append(raw)
                    g["filtered"].append(filt)
                    if contiguous and key in previous_kp:
                        for j, label in enumerate(("raw_delta", "filtered_delta")):
                            v = next_kp[key][j]
                            old = previous_kp[key][j]
                            g[label].append(tuple(v[i]-old[i] for i in range(2)))
            elif name == "b54/jitter/color":
                color_reasons[row.get("orientation_reason","NOT_RUN")] += 1
                color_frames.append({"stamp_ns": stamp, "sequence": seq, "camera":camera, **row})
            elif name == "b54/jitter/tower":
                tower_types[row.get("tower_display_type","MISSING")] += 1
                tower_actions[row.get("tower_display_action","MISSING")] += 1
                # Key by actual bottom-layer track, not GUI tower number.
                key = epoch + (row["bottom_track_id"],)
                if row["bottom_track_id"] == "0" or key in next_towers:
                    continue
                next_towers[key] = (int(row["layers"]), vector(row.get("audit_tower_center_m"), 3))
        if contiguous:
            pair_count += 1
            present_loss += len(previous_towers.keys()-next_towers.keys())
            present_gain += len(next_towers.keys()-previous_towers.keys())
            complete_loss += bool(previous_towers and not next_towers)
            complete_gain += bool(next_towers and not previous_towers)
            for key in previous_towers.keys() & next_towers.keys():
                old, new = previous_towers[key], next_towers[key]
                transitions += 1
                changes += old[0] != new[0]
                if old[0] == new[0] and old[1] is not None and new[1] is not None:
                    centers.append(1000*math.dist(old[1], new[1]))
        previous_kp, previous_towers = next_kp, next_towers
        previous = epoch, seq, stamp
    points = []
    for key, group in sorted(kp.items(), key=lambda item: str(item[0])):
        row = {"camera": key[0], "calibration_epoch": key[1], "reference_epoch": key[2],
               "track": key[3], "class": key[4], "keypoint": key[5], "n": len(group["raw"])}
        for label, samples in group.items():
            row[label+"_std_xy_px"] = [std([v[i] for v in samples]) for i in range(2)]
        row["delta_samples"] = len(group["raw_delta"])
        points.append(row)
    return {"frames": len(frames)-duplicate, "duplicate_frames": duplicate,
            "sequence_or_epoch_gaps": gaps, "contiguous_pairs": pair_count,
            "kalman_modes": sorted(modes), "assembly_attempts": attempts,
            "ambiguous_attempts": ambiguous, "short_chains": short,
            "ambiguous_attempt_fraction": ambiguous/attempts if attempts else None,
            "ambiguous_frame_fraction_given_attempt": amb_frames/eligible_frames if eligible_frames else None,
            "same_bottom_track_layer_pairs": transitions,
            "layer_changes": changes, "layer_changes_per_100_pairs": 100*changes/transitions if transitions else None,
            "layer_changes_per_100_contiguous_frame_pairs": 100*changes/pair_count if pair_count else None,
            "tower_identity_losses": present_loss, "tower_identity_gains": present_gain,
            "all_towers_disappeared_events": complete_loss, "all_towers_reappeared_events": complete_gain,
            "tower_center_jump_samples": len(centers), "tower_center_jump_p95_mm": p95(centers),
            "tower_held_frames": held_frames,
            "tower_display_types": dict(tower_types), "tower_display_actions": dict(tower_actions),
            "color_reasons": dict(color_reasons), "color_frames": color_frames,
            "keypoints": points}

def load_bag(path, storage):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from diagnostic_msgs.msg import DiagnosticArray
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    if TOPIC not in {x.name for x in reader.get_all_topics_and_types()}:
        raise SystemExit("No jitter topic: start B54 with B54_JITTER_AUDIT=1 before recording.")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    frames = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        m = deserialize_message(data, DiagnosticArray)
        stamp = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
        frames.append((stamp, m.header.frame_id,
                       [(s.name, {v.key:v.value for v in s.values}) for s in m.status]))
    return frames

def self_test():
    def frame(seq, layers, x, amb=0):
        rows = [("b54/jitter/frame", {"sequence":str(seq), "epoch":"1", "reference_epoch":"1",
                 "assembly_attempts":"1", "assembly_ambiguous":str(amb),
                 "assembly_short":"0", "display_kalman_enabled":"true"}),
                ("b54/jitter/pose", {"track":"4","class":"2","raw_0":f"{seq},1",
                                     "filtered_0":"2,1"})]
        if layers:
            rows.append(("b54/jitter/tower", {"bottom_track_id":"1","layers":str(layers),
                                              "audit_tower_center_m":f"{x},0,1"}))
        return (1_000_000_000 + seq*33_000_000, "camera", rows)
    result = analyze([frame(1,2,0),frame(2,2,.004),frame(3,0,0,1),
                      frame(4,2,.004),frame(5,3,.004),frame(7,2,1)])
    assert result["ambiguous_attempts"] == 1
    assert result["all_towers_disappeared_events"] == 1
    assert result["all_towers_reappeared_events"] == 1
    assert result["layer_changes"] == 1
    assert result["sequence_or_epoch_gaps"] == 1
    assert abs(result["tower_center_jump_p95_mm"]-4) < 1e-9
    assert result["keypoints"][0]["filtered_std_xy_px"] == [0.,0.]
    assert result["keypoints"][0]["delta_samples"] == 4
    print("PASS synthetic jitter audit: ambiguity, dropout, layer changes, gaps and center jump")

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", nargs="?")
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--storage", default="sqlite3")
    p.add_argument("--json", dest="output", help="write complete per-keypoint JSON")
    a = p.parse_args()
    if a.self_test:
        self_test()
        return
    if not a.bag:
        p.error("bag is required unless --self-test is used")
    frames = load_bag(a.bag, a.storage)
    if not frames:
        raise SystemExit("No jitter samples recorded")
    result = analyze(frames)
    print(json.dumps({k:v for k,v in result.items() if k not in ("keypoints","color_frames")}, indent=2))
    print("track class kp n raw_std_x/y filtered_std_x/y raw_delta_std_x/y filtered_delta_std_x/y")
    for r in result["keypoints"]:
        def fmt(key):
            return "/".join("--" if x is None else "%.2f"%x for x in r[key])
        print(r["track"],r["class"],r["keypoint"],r["n"],
              *(fmt(k+"_std_xy_px") for k in ("raw","filtered","raw_delta","filtered_delta")))
    if a.output:
        with open(a.output,"w",encoding="utf-8") as f:
            json.dump(result,f,indent=2,ensure_ascii=False)
if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Replay only recorded two-layer association. Pass one or more extracted debug session directories.

Older traces lack per-layer depth and the original reset reason. For these,
use the recorded pair mean and infer local VO transitions. Results are a
comparison of association policies, not precision/recall or full RGB-D replay.
"""
import argparse
import gzip
import json
import re
import subprocess
import tempfile
from pathlib import Path

PAIR = re.compile(r"lo=(\d+):(\d+) hi=(\d+):(\d+) code=([RB]{2}) score=([.\d]+) depth=([.\d]+)")


def recorded_frames(root):
    trace = root / "frames/trace"
    frames = {}
    for path in sorted(trace.glob("*.jsonl.gz")):
        if path.is_symlink():
            continue
        with gzip.open(path, "rb") as stream:
            for line in stream:
                if b'b54/trace/geometry"' not in line:
                    continue
                msg = json.loads(line)
                raw, masks, header = [], {}, None
                for row in msg.get("rows", []):
                    name = row["name"]
                    if name == "b53/frame":
                        header = dict(row["values"])
                    elif name == "b54/trace/geometry_pose_input":
                        r = dict(row["values"])
                        masks["5", r.get("index")] = r.get("class"), r.get("box")
                    elif name in ("b54/trace/geometry_seg_input", "b131/association"):
                        r = dict(row["values"])
                        mask = r.get("class"), r.get("box")
                        if name == "b54/trace/geometry_seg_input":
                            raw.append(mask)
                        else:
                            masks["2" if r.get("source") == "crop" else "0", r.get("index")] = mask
                if header and "display_reset_count" in header:
                    masks.update({("0", str(i)): v for i, v in enumerate(raw)})
                    key = int(header["sequence"]), int(msg["stamp_ns"])
                    frames[key] = header, masks
    if not frames:
        raise ValueError(f"No geometry frames in {trace}")
    return sorted(frames.items())


def stream_for(root):
    previous, skipped, estimated = None, 0, 0
    lines = []
    for (_, stamp), (head, masks) in recorded_frames(root):
        reset = int(head["display_reset_count"])
        reason = head.get("track_reference_reason")
        event = 0 if previous == reset else 2
        if previous is not None and reset == previous + 1 and reason in ("TF_LOST", "RGBD_VISUAL_ODOM_INIT"):
            event = 1
        if previous == reset and reason == "RGBD_VISUAL_ODOM_INIT":
            event = 3
        event = int(head.get("b132_reference_event", event))
        previous = reset
        pairs = []
        for i in range(int(head.get("b132_observed_pair_count", 0))):
            match = PAIR.fullmatch(head.get(f"b132_observed_pair_{i}", ""))
            if not match:
                skipped += 1
                continue
            sl, il, su, iu, code, score, mean = match.groups()
            depths = head.get(f"b132_layer_depths_{i}", "").split(",")
            approx = len(depths) != 2
            if approx:
                depths = [mean, mean]
            # Legacy logs cannot reconstruct the native contour. Do not
            # credit a contact vote from overlap or from a box score.
            parts = [code, score, mean, head.get(f"b132_contact_vote_{i}", "0")]
            for k, ref in enumerate(((sl, il), (su, iu))):
                color, box = masks.get(ref, (None, None))
                if color not in ("0", "1") or "RB"[int(color)] != code[k] or not box or len(box.split(",")) != 4:
                    skipped += 1
                    break
                parts.extend([ref[0], depths[k], *box.split(",")])
            else:
                pairs.append(" ".join(parts))
                estimated += approx
        affine = head.get("b132_pair_affine", "0").replace(",", " ")
        lines.append(f"{stamp} {event} {len(pairs)} {affine} " + " ".join(pairs))
    print(root.name, "unresolved_pairs=", skipped, "mean_depth_pairs=", estimated, flush=True)
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", type=Path, nargs="+")
    args = parser.parse_args()
    common = Path(__file__).resolve().parents[1] / "nvwa_common"
    with tempfile.TemporaryDirectory() as out:
        exe = Path(out) / "association"
        subprocess.run(["g++", "-std=c++17", "-O2", "-I", common / "include",
                        common / "test/b132_association_replay.cpp", "-o", exe], check=True)
        for session in args.sessions:
            subprocess.run([exe], check=True, input=stream_for(session), text=True)


if __name__ == "__main__":
    main()

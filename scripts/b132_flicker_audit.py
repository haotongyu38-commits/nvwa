#!/usr/bin/env python3
"""B132 far/tower-card flicker audit.

Reads every trace ring buffer under <debug>/frames/trace, keeps the unique
geometry frames in `sequence` order and measures how often the DISPLAYED tower
card set changes from one consecutive frame to the next.

Per-frame fields come from the b53/frame and b54/trace/geometry rows, so the
card identity is the semantic display id carried by the
`tower_card_current_<id>` / `tower_display_hold_<id>` keys.  Nothing here is
ground truth: counts are observations of one recorded session.
"""
import argparse
import gzip
import json
import re
from collections import Counter, defaultdict
from pathlib import Path

TRACE = "/br/diagnostics/b54_trace"
GEOM = "b54/trace/geometry"
CARD_CURRENT = re.compile(r"^tower_card_current_(\d+)$")
CARD_HOLD = re.compile(r"^tower_display_hold_(\d+)$")

# Gates whose per-frame value is useful to explain a display transition.
GATES = ("seg_total", "seg_count", "geom_audit_candidates", "geom_audit_cad_available",
         "b131_proposal", "b131_crop_pass", "b131_result", "b131_parent",
         "b131_pair_admitted", "b131_crop_detect", "b131_crop_seg",
         "b56_upper_verified_count", "b56_upper_partial_count", "b56_upper_inferred_count",
         "tower_display_count", "tower_display_held", "tower_display_only_holds",
         "tower_display_short_top_holds", "tower_display_image_supported_holds",
         "tower_display_complete", "tower_display_three_layer", "tower_display_wrong",
         "tower_display_soft_contact", "tower_current_chain_count",
         "tower_pose_valid_count", "b132_geometric_card_count",
         "b132_observed_only_count", "tower_gravity_valid", "rgbd_sync",
         "display_reset_count", "geometry_skipped", "geometry_expired")


def frames_from_trace(root):
    trace = next((p for p in (root / "frames/trace", root / "trace") if p.is_dir()), root)
    files = [trace] if trace.is_file() else sorted(p for p in trace.glob("*.jsonl.gz") if not p.is_symlink())
    seen, out = set(), []
    for path in files:
        try:
            fh = gzip.open(path, "rb")
        except OSError:
            continue
        with fh:
            for line in fh:
                if b"b54/trace/geometry" not in line:
                    continue
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue
                if msg.get("topic") != TRACE:
                    continue
                header = geom = None
                for row in msg.get("rows", []):
                    if row["name"] == "b53/frame":
                        header = dict(row["values"])
                    elif row["name"] == GEOM:
                        geom = dict(row["values"])
                if not header or not geom:
                    continue
                key = (msg.get("stamp_ns"), geom.get("sequence"))
                if key in seen:
                    continue
                seen.add(key)
                out.append((msg.get("stamp_ns"), geom, header))
    out.sort(key=lambda x: int(x[1]["sequence"]))
    return out


def card_state(frame):
    """(current ids, held ids, display count) for one frame."""
    values = frame["_values"]
    current = sorted(int(m.group(1)) for k in values for m in [CARD_CURRENT.match(k)] if m and values[k] == "true")
    held = sorted(int(m.group(1)) for k in values for m in [CARD_HOLD.match(k)] if m)
    return current, held, int(values.get("tower_display_count", 0) or 0)


def present_set(frame):
    """Displayed card identities in one frame.

    The display identity is `tower_card_current_<display id>`.  The
    `tower_display_hold_<source id>` keys are a DIFFERENT namespace: they carry
    the per-acquisition source id and a hold reason (NONE / INCOMPLETE_VETO /
    ...), so they must never be merged into the identity set - doing so invents
    identities that never existed on screen.
    """
    current, _held_ids, count = card_state(frame)
    return set(current), current, count


def runs(bits):
    """[(value, length)] over a boolean/​int sequence."""
    if not bits:
        return []
    out = []
    cur, n = bits[0], 1
    for b in bits[1:]:
        if b == cur:
            n += 1
        else:
            out.append((cur, n))
            cur, n = b, 1
    out.append((cur, n))
    return out


def load_frames(root):
    frames = []
    for stamp, geom, header in frames_from_trace(root):
        values = {**header, **geom}
        frames.append({"_stamp": int(stamp), "_seq": int(geom["sequence"]), "_values": values})
    return frames


def audit(frames):
    n = len(frames)
    seqs = [f["_seq"] for f in frames]
    consecutive = [seqs[i] == seqs[i - 1] + 1 for i in range(1, n)]
    present = []
    current = []
    counts = []
    for f in frames:
        ids, cur, count = present_set(f)
        present.append(ids)
        current.append(cur)
        counts.append(count)

    # Frame-to-frame display transitions on truly consecutive frames.
    transitions = []          # (index, kind, before, after)
    per_object = defaultdict(lambda: {"appear": 0, "disappear": 0, "frames": 0, "first": None, "last": None})
    for i in range(1, n):
        if not consecutive[i - 1]:
            continue
        before, after = present[i - 1], present[i]
        for oid in after - before:
            per_object[oid]["appear"] += 1
            transitions.append((i, "appear", oid, sorted(after)))
        for oid in before - after:
            per_object[oid]["disappear"] += 1
            transitions.append((i, "disappear", oid, sorted(before)))
    for i, ids in enumerate(present):
        for oid in ids:
            e = per_object[oid]
            e["frames"] += 1
            e["first"] = seqs[i] if e["first"] is None else e["first"]
            e["last"] = seqs[i]

    count_transitions = sum(
        1 for i in range(1, n) if consecutive[i - 1] and counts[i] != counts[i - 1])
    presence_transitions = sum(
        1 for i in range(1, n) if consecutive[i - 1] and bool(counts[i]) != bool(counts[i - 1]))

    # Which recorded gate flips together with a card-count change?
    flapping = Counter()
    pair_counter = Counter()
    for i in range(1, n):
        if not consecutive[i - 1] or counts[i] == counts[i - 1]:
            continue
        a, b = frames[i - 1]["_values"], frames[i]["_values"]
        changed = False
        for g in GATES:
            if a.get(g, "") != b.get(g, ""):
                pair_counter[(g, a.get(g, "") or "-", b.get(g, "") or "-")] += 1
                changed = True
        if changed:
            flapping["gate_changed"] += 1
        # classify the off frame
        if not counts[i]:
            v = b
            if (v.get("seg_total", "1") or "0") == "0":
                flapping["off_when_no_seg_total"] += 1
            elif (v.get("geom_audit_cad_available", "1") or "0") == "0":
                flapping["off_when_no_cad"] += 1
            elif (v.get("b131_proposal") == "NO_SEG"):
                flapping["off_when_NO_SEG"] += 1
            else:
                flapping["off_other"] += 1

    # On/off run length histograms of the displayed count.
    count_runs = runs(counts)
    identity_serial = Counter()
    for f in frames:
        ids, _, _ = present_set(f)
        for oid in ids:
            identity_serial[oid] += 1

    summary = {
        "frames": n,
        "sequence_first": seqs[0],
        "sequence_last": seqs[-1],
        "non_consecutive_pairs": consecutive.count(False),
        "frames_with_card": sum(1 for c in counts if c),
        "frames_without_card": sum(1 for c in counts if not c),
        "count_transitions": count_transitions,
        "presence_transitions": presence_transitions,
        "object_transitions": len(transitions),
        "flickering_objects": sum(1 for e in per_object.values()
                                  if e["appear"] and e["disappear"]),
        "display_identities": len(per_object),
        "per_object": {str(k): v for k, v in sorted(per_object.items())},
        "count_run_histogram": {f"{a}x{b}": c for (a, b), c in Counter(count_runs).most_common()},
        "count_runs": len(count_runs),
        "mean_count": sum(counts) / n if n else 0.0,
        "count_std": (sum((c - sum(counts) / n) ** 2 for c in counts) / n) ** 0.5 if n else 0.0,
        "off_reason": {k: v for k, v in flapping.items()},
        "gate_flips_on_transition": [
            {"gate": g, "from": a, "to": b, "n": c}
            for (g, a, b), c in pair_counter.most_common(40)],
    }
    return summary, frames


CARD_ID = re.compile(r"^tower_card_id_(\d+)$")
CARD_BOX = re.compile(r"^b121_rendered_box_(\d+)$")
CARD_CODE = re.compile(r"^tower_debug_code_(\d+)$")
CARD_CURRENT_ANY = re.compile(r"^tower_card_current_(\d+)$")
CARD_OBS = re.compile(r"^tower_card_observed_only_(\d+)$")


def card_rows(frames, out):
    """One row per displayed card per frame, for the offline replay.

    Columns: sequence, stamp_ns, id, observed_only, current, x1, y1, x2, y2, code
    The raw card list is exactly what the node published for that frame
    (tower_card_id_<row>, b121_rendered_box_<id>, tower_debug_code_<id>,
    tower_card_observed_only_<id>, tower_card_current_<id>).
    """
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", encoding="utf-8") as fh:
        fh.write("sequence\tstamp_ns\tid\tobserved_only\tcurrent\tx1\ty1\tx2\ty2\tcode\n")
        for f in frames:
            v = f["_values"]
            ids = []
            for k in v:
                m = CARD_ID.match(k)
                if m:
                    row = m.group(1)
                    tid = v[k]
                    if tid:
                        ids.append((row, tid))
            wrote = False
            for row, tid in sorted(ids, key=lambda x: int(x[0])):
                box = v.get("b121_rendered_box_" + tid)
                if not box or len(box.split(",")) != 4:
                    continue
                code = v.get("tower_debug_code_" + tid, "")
                obs = v.get("tower_card_observed_only_" + tid, "false") == "true"
                cur = v.get("tower_card_current_" + tid, "true") == "true"
                fh.write("\t".join([str(f["_seq"]), str(f["_stamp"]), str(tid),
                                    "true" if obs else "false", "true" if cur else "false",
                                    *box.split(","), code]) + "\n")
                wrote = True
            if not wrote:
                # One explicit "no card in this frame" row so the replay sees the
                # real frame cadence, including the empty frames.
                fh.write("\t".join([str(f["_seq"]), str(f["_stamp"]), "0", "false",
                                    "false", "0", "0", "0", "0", ""]) + "\n")


def trace_rows(frames, out):
    with out.open("w", encoding="utf-8") as fh:
        fh.write("sequence\tstamp_ns\tcard_count\tdisplay_ids\tcurrent_ids\tseg_total\tproposal\tresult\t"
                 "cad_available\tupper_verified\tupper_partial\tupper_inferred\theld\tpose_valid\n")
        for f in frames:
            v = f["_values"]
            ids, cur, count = present_set(f)
            fh.write("\t".join([
                str(f["_seq"]), str(f["_stamp"]), str(count),
                ",".join(str(x) for x in sorted(ids)),
                ",".join(str(x) for x in cur),
                v.get("seg_total", ""), v.get("b131_proposal", ""), v.get("b131_result", ""),
                v.get("geom_audit_cad_available", ""),
                v.get("b56_upper_verified_count", ""), v.get("b56_upper_partial_count", ""),
                v.get("b56_upper_inferred_count", ""),
                v.get("tower_display_held", ""), v.get("tower_pose_valid_count", "")]) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--out", type=Path, help="directory for flicker.json / flicker_trace.tsv")
    p.add_argument("--cards", type=Path, help="write the per-frame displayed card rows for replay")
    p.add_argument("--window", nargs=2, type=int, metavar=("SEQ0", "SEQ1"),
                   help="print the per-frame trace for this sequence range")
    args = p.parse_args()
    frames = load_frames(args.root)
    summary, frames = audit(frames)
    print(json.dumps({k: v for k, v in summary.items() if k != "per_object"}, indent=2, ensure_ascii=False))
    top = sorted(summary["per_object"].items(),
                 key=lambda kv: -(kv[1]["appear"] + kv[1]["disappear"]))[:12]
    print("top flicker identities:",
          json.dumps({k: v for k, v in top}, ensure_ascii=False))
    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
        (args.out / "flicker.json").write_text(
            json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        trace_rows(frames, args.out / "flicker_trace.tsv")
    if args.cards:
        card_rows(frames, args.cards)
    if args.window:
        lo, hi = args.window
        print("\nsequence\tcard\tids\tseg\tproposal\tresult\tcad\tup_v/p/i\theld\tpose_valid")
        for f in frames:
            if lo <= f["_seq"] <= hi:
                v = f["_values"]
                ids, _, count = present_set(f)
                print(f"{f['_seq']}\t{count}\t{','.join(map(str, sorted(ids))) or '-'}\t"
                      f"{v.get('seg_total', '')}\t{v.get('b131_proposal', '')}\t{v.get('b131_result', '')}\t"
                      f"{v.get('geom_audit_cad_available', '')}\t"
                      f"{v.get('b56_upper_verified_count', '')}/{v.get('b56_upper_partial_count', '')}/"
                      f"{v.get('b56_upper_inferred_count', '')}\t{v.get('tower_display_held', '')}\t"
                      f"{v.get('tower_pose_valid_count', '')}")


if __name__ == "__main__":
    main()

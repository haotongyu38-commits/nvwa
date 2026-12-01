#!/usr/bin/env python3
"""B121 diagnostic regression audit. Not an RGB-D replay or ground-truth evaluator.
Use complete rotation segments from ONE run. Compare only matching input bag,
configuration and source stamps. Missing metrics are reported, never zero-filled.
"""
import argparse
import collections
import gzip
import json
import math
import pathlib
import statistics


def number(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (ValueError, TypeError):
        return None


def quantile(xs, q):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    return xs[math.ceil(q * len(xs)) - 1]


def ratio(a, b):
    return a / b if b else None


def audit(paths, input_id):
    frames, gui, stats, sessions = {}, {}, {}, set()
    for path in paths:
        with (gzip.open(path, "rt") if str(path).endswith(".gz") else open(path)) as f:
            for line in f:
                event = json.loads(line)
                if event.get("kind") == "session":
                    sessions.add((event.get("start_unix_ns"), event.get("git_commit")))
                if event.get("kind") != "diag":
                    continue
                rows = [(r["name"], dict(r["values"])) for r in event.get("rows", [])]
                topic = event.get("topic")
                if topic == "/br/diagnostics/b54_trace":
                    trace = next((d for n,d in rows if n == "b54/trace/geometry"), None)
                    if trace is not None:
                        seq = int(trace["sequence"])
                        frames[seq] = (event.get("stamp_ns"), trace, rows)
                elif topic == "/br/diagnostics/b54_gui_trace":
                    for n,d in rows:
                        if n == "b54/trace/gui" and d.get("panel_task_sequence","").isdigit():
                            gui[int(d["panel_task_sequence"])] = d
                elif topic == "/br/diagnostics/box_pipeline_stats":
                    for n,d in rows:
                        if "geometry_fps" in d:
                            stats[event.get("stamp_ns")] = d
    if len(sessions) > 1:
        raise ValueError("mixed sessions: pass rotation segments from one recording only")
    if not frames:
        raise ValueError("no geometry trace frames")
    seqs = sorted(frames)
    counts = collections.Counter()
    states = collections.Counter()
    actions = collections.Counter()
    slot_num = [0]*3
    slot_den = [0]*3
    geom_ms, tracker_ms, roi_ms = [], [], []
    previous = None
    for seq in seqs:
        stamp,trace,rows = frames[seq]
        d = next((d for n,d in rows if n == "b53/frame"), {})
        geom_ms.append(number(trace.get("geometry_ms")))
        tracker_ms.append(number(d.get("b121_track_ms")))
        single = d.get("tower_display_count") == "1"
        counts["single_tower"] += single
        counts["full_current"] += d.get("tower_display_metric_full_current") == "true"
        counts["synced"] += d.get("rgbd_sync") in ("EXACT","APPROX")
        counts["tracked_drawn"] += int(d.get("b121_drawn","0"))
        counts["track_attempts"] += int(d.get("b121_attempts","0"))
        if single:
            actions[d.get("tower_display_action_current","MISSING")] += 1
            states[d.get("tower_semantic_state","MISSING")] += 1
        tower = next((x for n,x in rows if n == "b54/trace/tower_input"), None)
        # This is slot CAD availability conditional on one current chain,
        # not ground-truth recall over absent objects.
        if tower and sum(n=="b54/trace/tower_input" for n,_ in rows)==1:
            ids = tower.get("observed_slot_tracks","").split(",")
            if len(ids)==3:
                for k,val in enumerate(ids):
                    slot_den[k]+=1
                    slot_num[k]+=val.isdigit() and int(val)>0
        g = gui.get(seq,{})
        label = g.get("panel_result_label")
        if label: counts["gui_observed"]+=1
        if label and label.startswith("当前确认"):counts["gui_current"]+=1
        if single:
            now = (seq,d.get("tower_display_id"),d.get("tower_display_action_current"),label)
            if previous and now[0]==previous[0]+1 and now[1] and previous[1]:
                counts["adjacent_tower_pairs"]+=1
                counts["adjacent_display_id_changes"]+=now[1]!=previous[1]
                if now[1]==previous[1]:
                    counts["same_id_pairs"]+=1
                    counts["action_changes"]+=now[2]!=previous[2]
                    if now[3] and previous[3]:
                        counts["gui_pairs"]+=1
                        counts["gui_changes"]+=now[3]!=previous[3]
            previous=now
        else: previous=None
    n=len(seqs)
    metrics={
        "metric_full_rate_all_frames":ratio(counts["full_current"],n),
        "single_tower_rate":ratio(counts["single_tower"],n),
        "sync_rate":ratio(counts["synced"],n),
        "adjacent_display_id_change_rate":ratio(counts["adjacent_display_id_changes"],counts["adjacent_tower_pairs"]),
        "same_id_action_change_rate":ratio(counts["action_changes"],counts["same_id_pairs"]),
        "same_id_gui_change_rate":ratio(counts["gui_changes"],counts["gui_pairs"]),
        "gui_current_rate":ratio(counts["gui_current"],counts["gui_observed"]),
        "geometry_p50_ms":quantile(geom_ms,.50),"geometry_p95_ms":quantile(geom_ms,.95),
        "b121_track_p95_ms":quantile(tracker_ms,.95),
        "geometry_fps_median":statistics.median(v) if (v:=[x for d in stats.values() if (x:=number(d.get("geometry_fps"))) is not None]) else None,
    }
    for k,name in enumerate(("bottom","middle","top")):
        metrics[name+"_cad_rate_given_chain"]=ratio(slot_num[k],slot_den[k])
    for name in ("preprocess","pose_wall","seg_wall"):
        for p in ("p50","p95"):
            # Median of reported rolling-window quantiles, not global quantile.
            values=[x for d in stats.values() if (x:=number(d.get(name+"_"+p+"_ms"))) is not None]
            metrics[name+"_rolling_"+p+"_median_ms"]=statistics.median(values) if values else None
    return {"schema":1,"input_id":input_id,"sessions":[list(x) for x in sessions],
            "frames":n,"sequence_first":seqs[0],"sequence_last":seqs[-1],
            "sequence_gaps":seqs[-1]-seqs[0]+1-n,
            "source_stamp_ns":[frames[s][0] for s in seqs],
            "counts":dict(counts),"slot_denominators":slot_den,"actions":dict(actions),
            "semantic_states":dict(states),"metrics":metrics}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("logs",nargs="+",type=pathlib.Path)
    p.add_argument("--input-id",required=True,help="recorded bag SHA or descriptive live run identifier")
    p.add_argument("--out",required=True,type=pathlib.Path)
    p.add_argument("--baseline",type=pathlib.Path)
    args=p.parse_args()
    result=audit(args.logs,args.input_id)
    args.out.parent.mkdir(parents=True,exist_ok=True)
    with args.out.open("x") as f:json.dump(result,f,indent=2,ensure_ascii=False)
    print(json.dumps({k:v for k,v in result.items() if k!="source_stamp_ns"},indent=2,ensure_ascii=False))
    if not args.baseline:return
    base=json.loads(args.baseline.read_text())
    if base["input_id"]!=result["input_id"] or base["source_stamp_ns"]!=result["source_stamp_ns"]:
        raise SystemExit("INCOMPARABLE: input ID or ordered source stamps differ. No regression verdict.")
    warnings=[]
    for key,old in base["metrics"].items():
        new=result["metrics"].get(key)
        if old is None or new is None:
            print("UNAVAILABLE",key);continue
        if key.startswith("b121_"):continue
        lower_is_better="change_rate" in key or key.endswith("_ms")
        if (new>old if lower_is_better else new<old):
            warnings.append((key,old,new))
    for key,old,new in warnings:print("REGRESSION",key,old,"->",new)
    if warnings:raise SystemExit(1)
    print("No adverse change in comparable available diagnostic metrics; not a ground-truth accuracy certificate.")


if __name__=="__main__":
    main()

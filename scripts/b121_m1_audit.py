#!/usr/bin/env python3
"""Deduplicated B121 M1 audit; no fit/ground-truth claim.
Use complete rotation segments from one session. Only b54_trace geometry
records count; sampled task_preview and GUI messages never enter the funnel.
For signed bias analysis use a dedicated camera-and-tower-static recording.
"""
import argparse
import collections as C
import gzip
import json
import math
import statistics as S


def vec(value, n=3):
    try:
        a = [float(x) for x in value.split(",")]
        return a if len(a) == n and all(map(math.isfinite, a)) else None
    except (AttributeError, ValueError):
        return None


def nums(value):
    return dict(x.split("=", 1) for x in value.split() if "=" in x)


def scalar(value):
    try:
        x = float(value)
        return x if math.isfinite(x) and x >= 0 else None
    except (TypeError, ValueError):
        return None


def dist(values):
    a = sorted(v for v in values if v is not None)
    if not a:
        return {"n": 0}
    return {"n": len(a), "min": a[0], "mean": S.mean(a), "p50": S.median(a),
            "p90": a[math.ceil(.90*len(a))-1], "p95": a[math.ceil(.95*len(a))-1], "max": a[-1]}


def signed(values):
    if not values:
        return {"n": 0}
    axes = list(zip(*values))
    return {"n": len(values), "mean_xyz_mm": [S.mean(v) for v in axes],
            "sd_xyz_mm": [S.stdev(v) if len(v)>1 else None for v in axes],
            "norm_distribution_mm": dist([math.sqrt(sum(x*x for x in v)) for v in values])}


def audit(paths, first=None, last=None, static=False):
    frames, sessions = {}, set()
    duplicates = 0
    for path in paths:
        op = gzip.open if str(path).endswith(".gz") else open
        with op(path, "rt", encoding="utf-8") as f:
            for line in f:
                e = json.loads(line)
                if e.get("kind") == "session":
                    sessions.add((e.get("start_unix_ns"), e.get("git_commit")))
                if e.get("kind") != "diag" or e.get("topic") != "/br/diagnostics/b54_trace":
                    continue
                rows = {r["name"]: dict(r["values"]) for r in e.get("rows", [])
                        if r["name"] in ("b54/trace/geometry", "b53/frame")}
                if "b54/trace/geometry" not in rows or "b53/frame" not in rows:
                    continue
                seq = int(rows["b54/trace/geometry"]["sequence"])
                if (first is not None and seq < first) or (last is not None and seq > last):
                    continue
                value = (e.get("stamp_ns"), rows["b53/frame"])
                if seq in frames:
                    if frames[seq] != value:
                        raise ValueError(f"conflicting duplicate sequence {seq}")
                    duplicates += 1
                frames[seq] = value
    if len(sessions) > 1 or not frames:
        raise ValueError("need one nonempty session with geometry trace")
    counts, reasons, stages, draw, optimizer = (C.Counter() for _ in range(5))
    rank, probes, pairs = C.Counter(), C.Counter(), C.Counter()
    metric, shifts, group_shifts = C.defaultdict(list), C.defaultdict(list), C.defaultdict(list)
    type_counts = C.defaultdict(C.Counter)
    slot_rms = C.defaultdict(list)
    slot_signed = C.defaultdict(list)
    slot_pairs = C.defaultdict(C.Counter)
    for seq, (_, d) in sorted(frames.items()):
        def count(key):
            return int(d.get(key, "0"))
        attempt, accepted, drawn = (count("b121_"+k) for k in ("attempts","accepted","drawn"))
        counts["attempts"] += attempt
        counts["accepted"] += accepted
        counts["drawn"] += drawn
        if "b121_optimizer_accepted" in d:
            counts["optimizer_counter_frames"] += 1
            counts["optimizer_accepted"] += count("b121_optimizer_accepted")
        if accepted:
            draw[d.get("b121_draw_reject_reason","MISSING")] += 1
        if not attempt:
            continue
        stage = d.get("b121_accept_stage","MISSING")
        reason = d.get("b121_accept_reject_reason","MISSING")
        stages[stage] += 1
        reasons[reason] += 1
        if stage != "SEED_ONLY":
            counts["non_seed_attempts"] += 1
        if stage not in ("SEED_ONLY","MISSING") and count("b121_optimizer_accepted"):
            pairs["optimizer_pass_"+stage] += 1
        fits = [(k[len("b121_fit_"):], nums(v)) for k,v in d.items() if k.startswith("b121_fit_")]
        if len(fits) != 1:
            counts["unexpected_fit_count"] += 1
            continue
        ident, fit = fits[0]
        optimizer[d.get("b121_optimizer_reason_"+ident,"MISSING")] += 1
        rank[fit.get("rank","MISSING")] += 1
        for k in ("rms_mm","raw_rms_mm","shift_mm","angle_deg"):
            v = scalar(fit.get(k))
            if v is not None:
                metric[k].append(v)
                metric[reason+"/"+k].append(v)
        for k in ("solver_ms","track_ms"):
            v = scalar(d.get("b121_"+k))
            if v is not None:
                metric[k].append(v)
                metric[stage+"/"+k].append(v)
        typ = d.get("b121_attempt_type_"+ident,"MISSING")
        pairs[typ+" / "+stage+" / "+d.get("b121_draw_reject_reason","MISSING")] += 1
        t=type_counts[typ]
        t["attempts"]+=1
        t["stage/"+stage]+=1
        t["reason/"+reason]+=1
        t["accepted"]+=accepted
        t["drawn"]+=drawn
        if stage not in ("SEED_ONLY","MISSING"):
            t["non_seed_attempts"]+=1
        for k in range(3):
            suffix=ident+"_"+str(k)
            row=nums(d.get("b121_slot_residual_"+suffix,""))
            if not row:
                continue
            n=scalar(row.get("n"))
            raw=scalar(row.get("raw_rms_mm"))
            cand=scalar(row.get("candidate_rms_mm"))
            for group in (typ+"/slot"+str(k),typ+"/slot"+str(k)+"/"+reason):
                counter=slot_pairs[group]
                counter["diagnostic_frames"]+=1
                if n is not None:
                    slot_rms[group+"/reference_points"].append(n)
                if raw is None or cand is None:
                    counter["residual_not_evaluated"]+=1
                    continue
                counter["paired_residual_frames"]+=1
                counter["candidate_gt_6mm"]+=cand>6.
                counter["candidate_gt_8mm"]+=cand>8.
                counter["candidate_gt_raw_plus_1_5mm"]+=cand>raw+1.5
                counter["candidate_improved"]+=cand<raw
                slot_rms[group+"/raw_rms_mm"].append(raw)
                slot_rms[group+"/candidate_rms_mm"].append(cand)
                slot_signed[group+"/candidate_minus_raw_rms_mm"].append(cand-raw)
                # Signed surface residual is valid only when paired RMS is present.
                for key in ("raw_signed_mm","candidate_signed_mm"):
                    try:
                        value=float(row[key])
                    except (KeyError,ValueError):
                        continue
                    if math.isfinite(value):
                        slot_signed[group+"/"+key].append(value)
        for name in ("b121_shift_optical_mm_","b121_common_minus_independent_mm_",
                     "b121_candidate_minus_independent_mm_","b121_slot_shift_optical_mm_"):
            suffixes = [ident] if name=="b121_shift_optical_mm_" else [ident+"_"+str(k) for k in range(3)]
            for suffix in suffixes:
                v = vec(d.get(name+suffix))
                if v is None:
                    continue
                label = name.rstrip("_") + ("" if suffix==ident else "/slot"+suffix.rsplit("_",1)[1])
                shifts[label].append(v)
                shifts[label+"/"+reason].append(v)
                group_shifts[label+"/source"+ident].append(v)
        a = nums(d.get("b121_probe_audit_"+ident,""))
        if a:
            probes["audit_frames"] += 1
            for k in ("evaluated","planned","valid","outside","duplicate","invalid","borderline"):
                probes[k] += int(a[k])
            if accepted and a["evaluated"] != "1":
                probes["accepted_without_evaluated_probe"] += 1
            dep = nums(d.get("b121_depth_probe_"+ident,""))
            if dep:
                probes["free"] += int(dep["free"])
                probes["occluded"] += int(dep["occluded"])
                probes["support"] += sum(map(int, dep["support"].split("/")))
            probes["observed_"+a["observed"]] += 1
    seqs = sorted(frames)
    return {"sessions":[list(x) for x in sessions],"unique_frames":len(frames),
            "duplicate_trace_records":duplicates,"sequence_first":seqs[0],"sequence_last":seqs[-1],
            "sequence_gaps":seqs[-1]-seqs[0]+1-len(seqs),
            "counts":dict(counts),"stages":dict(stages),"accept_reasons":dict(reasons),
            "optimizer_reasons":dict(optimizer),"draw_reasons_accepted":dict(draw),
            "rank_on_attempts":dict(rank),"stage_type_draw_cross_tab":dict(pairs),
            "distributions":{k:dist(v) for k,v in sorted(metric.items())},
            "probe_totals":dict(probes),
            "per_type_funnel":{k:{**dict(v),"non_seed_accept_rate":v["accepted"]/v["non_seed_attempts"] if v["non_seed_attempts"] else None} for k,v in sorted(type_counts.items())},
            "per_type_slot_residual_counts":{k:dict(v) for k,v in sorted(slot_pairs.items())},
            "per_type_slot_rms_distributions":{k:dist(v) for k,v in sorted(slot_rms.items())},
            "per_type_slot_signed_residuals":{k:dist(v) for k,v in sorted(slot_signed.items())},
            "signed_corrections":{k:signed(v) for k,v in sorted(shifts.items())},
            "signed_by_source_at_least_10_samples":{k:signed(v) for k,v in sorted(group_shifts.items()) if len(v)>=10},
            "static_declared":static,
            "interpretation":"Relative corrections only, not physical bias. Static capture must be independently verified. Missing metrics are not zeros."}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("logs",nargs="+")
    p.add_argument("--first",type=int)
    p.add_argument("--last",type=int)
    p.add_argument("--static",action="store_true",help="operator declares both camera and tower static")
    p.add_argument("--out")
    a = p.parse_args()
    result = audit(a.logs,a.first,a.last,a.static)
    content = json.dumps(result,ensure_ascii=False,indent=2)
    if a.out:
        with open(a.out,"x",encoding="utf-8") as f:
            f.write(content+"\n")
    print(content)


if __name__ == "__main__":
    main()

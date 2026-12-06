#!/usr/bin/env python3
"""Check the authoritative T1 ledger; do not mix shadow or task-preview rows."""
import argparse
import collections
import gzip
import json

KEYS = ("candidates", "attempted", "plane_measured", "cad_available",
        "preplane_failed", "postplane_failed", "skipped")

def inspect(records):
    frames = {}
    errors = []
    causes = {k: collections.Counter() for k in ("preplane", "postplane", "skipped")}
    totals = collections.Counter()
    for d in records:
        if d.get("topic") != "/br/diagnostics/b54_trace":
            continue
        rows = [(r["name"], dict(r.get("values", []))) for r in d.get("rows", [])]
        meta = next((v for n,v in rows if n == "b54/trace/geometry"), None)
        if meta is None:
            continue
        key = (d.get("stamp_ns"), meta.get("sequence"))
        summary = next((v for _,v in rows if v.get("geom_audit_schema") == "T1_V1"), None)
        if summary is None:
            errors.append((key, "missing T1 summary"))
            continue
        ledger = [v for n,v in rows if n == "b54/trace/geometry_audit"]
        signature = (summary, ledger)
        if key in frames:
            if frames[key] != signature:
                errors.append((key, "conflicting repeated frame"))
            continue
        frames[key] = signature
        counts = collections.Counter()
        ids = set()
        frame_causes = {k: collections.Counter() for k in causes}
        for v in ledger:
            idx = v.get("index")
            why = v.get("geom_fail_reason")
            if idx is None or idx in ids or v.get("sequence") != meta.get("sequence"):
                errors.append((key, "missing/duplicate index or sequence mismatch"))
            ids.add(idx)
            if not why or why in ("NOT_REACHED", "PLANE_AVAILABLE"):
                errors.append((key, "missing terminal reason"))
            flags = [v.get("geom_" + k) for k in ("attempted", "plane_measured", "cad_available")]
            if any(x not in ("true", "false") for x in flags):
                errors.append((key, "missing decision flag"))
            a,p,c = [x == "true" for x in flags]
            counts["candidates"] += 1
            if (p and not a) or (c and not p) or (c != (why == "OK")):
                errors.append((key, "inconsistent stage / reason"))
            if not a:
                counts["skipped"] += 1; frame_causes["skipped"][why] += 1
            else:
                counts["attempted"] += 1
                if not p:
                    counts["preplane_failed"] += 1; frame_causes["preplane"][why] += 1
                else:
                    counts["plane_measured"] += 1
                    if c:
                        counts["cad_available"] += 1
                    else:
                        counts["postplane_failed"] += 1; frame_causes["postplane"][why] += 1
        for k in KEYS:
            if summary.get("geom_audit_" + k) != str(counts[k]):
                errors.append((key, "summary mismatch: " + k))
        for group, prefix in (("preplane","geom_preplane_fail_"), ("postplane","geom_postplane_fail_"), ("skipped","geom_skipped_")):
            logged = {k[len(prefix):]: v for k,v in summary.items() if k.startswith(prefix)}
            expected = {k: str(v) for k,v in frame_causes[group].items()}
            if logged != expected:
                errors.append((key, "reason histogram mismatch: " + group))
            causes[group].update(frame_causes[group])
        if summary.get("geom_audit_closed") != "true":
            errors.append((key, "producer closure false"))
        totals.update(counts)
    return len(frames), totals, causes, errors

def self_test():
    summary = {"geom_audit_schema":"T1_V1","geom_audit_closed":"true",
               **{"geom_audit_"+k:str(v) for k,v in zip(KEYS,(3,2,1,1,1,0,1))},
               "geom_preplane_fail_SAMPLE_EMPTY":"1","geom_skipped_BUDGET":"1"}
    def row(i,a,p,c,why):
        return {"name":"b54/trace/geometry_audit","values":list({
            "index":str(i),"sequence":"1","geom_attempted":a,
            "geom_plane_measured":p,"geom_cad_available":c,"geom_fail_reason":why}.items())}
    frame = {"topic":"/br/diagnostics/b54_trace","stamp_ns":100,"rows":[
        {"name":"summary","values":list(summary.items())},
        {"name":"b54/trace/geometry","values":[["sequence","1"]]},
        row(0,"true","true","true","OK"),row(1,"true","false","false","SAMPLE_EMPTY"),
        row(2,"false","false","false","BUDGET")]}
    n,t,_,e = inspect([frame,frame])
    assert n == 1 and t["candidates"] == 3 and not e
    frame["rows"].pop()
    assert inspect([frame])[3]
    print("PASS synthetic accounting and dedup")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log",nargs="?")
    ap.add_argument("--self-test",action="store_true")
    args = ap.parse_args()
    if args.self_test:
        self_test()
        return
    if not args.log:
        ap.error("log required")
    op = gzip.open if args.log.endswith(".gz") else open
    with op(args.log,"rt",encoding="utf-8") as stream:
        n,totals,causes,errors = inspect(json.loads(x) for x in stream if x.strip())
    print("frames",n)
    print("totals",json.dumps(dict(totals),sort_keys=True))
    print("reasons",json.dumps({k:dict(v) for k,v in causes.items()},sort_keys=True))
    print("errors",len(errors),errors[:20])
    if not n or errors:
        raise SystemExit(1)

if __name__ == "__main__":
    main()

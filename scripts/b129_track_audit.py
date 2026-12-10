#!/usr/bin/env python3
"""B129 T4 stability audit: does display content hold still frame to frame?

Reads two replay runs (tracker on/off) and reports the quantities that the
operator actually experiences: how often the CAD set changes, how many
distinct identities are minted for a static scene, and how many frames were
held by coasting.
"""
import argparse, gzip, json, statistics
from pathlib import Path


def load(root):
    frames = []
    with gzip.open(root / "geometry.jsonl.gz", "rt", errors="replace") as fh:
        for line in fh:
            rec = json.loads(line)
            cad = 0
            ids = []
            states = {}
            tracks = 0
            for st in rec.get("status") or []:
                v = st.get("values") or {}
                name = st.get("name") or ""
                if name.startswith("b53/instance/"):
                    if str(v.get("geom_cad_available")) == "true":
                        cad += 1
                    tid = v.get("b129_track_id")
                    if tid is not None and str(tid) not in ("0", "None"):
                        ids.append(int(tid))
                        states[str(v.get("b129_track_state"))] = states.get(str(v.get("b129_track_state")), 0) + 1
                if name == "b53/frame":
                    for k in ("b129_track_new", "b129_track_confirmed", "b129_track_coasted", "b129_track_live"):
                        if k in v:
                            tracks = int(float(v[k]))
            frames.append(dict(cad=cad, ids=ids, states=states, live=tracks))
    return frames


def churn(frames):
    """Fraction of consecutive frames whose identity set is not a superset."""
    changed = 0
    total = 0
    for a, b in zip(frames, frames[1:]):
        sa, sb = set(a["ids"]), set(b["ids"])
        if not sa and not sb:
            continue
        total += 1
        if sa != sb:
            changed += 1
    return changed / max(1, total)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("on")
    ap.add_argument("off")
    args = ap.parse_args()
    report = {}
    for tag, path in (("track_on", args.on), ("track_off", args.off)):
        frames = load(Path(path))
        cads = [f["cad"] for f in frames]
        ids = [i for f in frames for i in f["ids"]]
        states = {}
        for f in frames:
            for k, v in f["states"].items():
                states[k] = states.get(k, 0) + v
        report[tag] = dict(
            frames=len(frames),
            cad_total=sum(cads),
            cad_mean=round(statistics.mean(cads), 2) if cads else 0,
            cad_std=round(statistics.pstdev(cads), 3) if len(cads) > 1 else 0,
            cad_switches=sum(1 for a, b in zip(cads, cads[1:]) if a != b),
            identity_churn=round(churn(frames), 3),
            distinct_ids=len(set(ids)),
            id_frames=len(ids),
            states=states,
        )
    on, off = report["track_on"], report["track_off"]
    report["verdict"] = dict(
        cad_delta=on["cad_total"] - off["cad_total"],
        cad_switch_reduction=off["cad_switches"] - on["cad_switches"],
        churn_off=off["identity_churn"],
        churn_on=on["identity_churn"],
    )
    print(json.dumps(report, indent=2))
    (Path(args.on) / "t4_stability.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()

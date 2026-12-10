#!/usr/bin/env python3
"""Offline probe for B129 S2: normal-discontinuity surface splitting.

Reads the P1 oracle export, splits each ROI by local-normal discontinuity and
sub-band depth steps, then asks the same bounded cuboid search whether a
*sub-region* can be explained at >=85% where the whole patch could not.

No ROS, no GPU, no rebuild. Pure re-analysis of already exported samples.
"""
import argparse, json, sys, math
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from b129_p1_oracle import band, search, ray_metrics, parse_row  # noqa: E402


def load(root):
    out = []
    with (root / "geometry.jsonl.gz").open("rb") as raw:
        import gzip
        with gzip.open(raw, "rt", errors="replace") as fh:
            for line in fh:
                rec = json.loads(line)
                for st in rec.get("status") or []:
                    v = st.get("values") or {}
                    if "b129_oracle_samples" not in v:
                        continue
                    try:
                        parsed = parse_row(v)
                        pixels = np.array([[float(x) for x in s.split(",")]
                                           for s in v["b129_oracle_samples"].split(";") if s])[:, :2]
                    except Exception:
                        continue
                    out.append((st.get("name"), pixels, parsed))
    return out


def build_grid(samples):
    grid = {}
    for i, s in enumerate(samples):
        grid[(int(s[0]), int(s[1]))] = i
    xs = sorted({k[0] for k in grid})
    dx = [b - a for a, b in zip(xs, xs[1:]) if b > a]
    stride = int(np.median(dx)) if dx else 1
    return grid, max(1, stride)


def normals(samples, grid, stride):
    """Local PCA normal for every sample using its 8 grid neighbours."""
    n = len(samples)
    pts = samples[:, 2:]
    nrm = np.full((n, 3), np.nan)
    for (px, py), i in grid.items():
        nb = []
        for ddx in (-stride, 0, stride):
            for ddy in (-stride, 0, stride):
                if ddx == 0 and ddy == 0:
                    continue
                j = grid.get((px + ddx, py + ddy))
                if j is not None:
                    nb.append(j)
        if len(nb) < 4:
            continue
        p = pts[nb] - pts[nb].mean(axis=0)
        try:
            w, v = np.linalg.eigh(p.T @ p)
        except np.linalg.LinAlgError:
            continue
        if w[0] > 0.25 * w[1]:  # not planar enough to trust
            continue
        nrm[i] = v[:, 0]
    return nrm


def split(samples, grid, stride, nrm, angle_deg, depth_bands):
    n = len(samples)
    parent = list(range(n))

    def root(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    coslim = math.cos(math.radians(angle_deg))
    pts = samples[:, 2:]
    for (px, py), i in grid.items():
        for ddx, ddy in ((stride, 0), (0, stride), (stride, stride), (-stride, stride)):
            j = grid.get((px + ddx, py + ddy))
            if j is None:
                continue
            b = band(min(pts[i, 2], pts[j, 2]))
            if abs(pts[i, 2] - pts[j, 2]) > depth_bands * b:
                continue
            ni, nj = nrm[i], nrm[j]
            if np.isfinite(ni).all() and np.isfinite(nj).all() and abs(ni @ nj) < coslim:
                continue
            if np.linalg.norm(pts[i] - pts[j]) > max(0.075, 4 * b):
                continue
            parent[root(j)] = root(i)
    groups = {}
    for (px, py), i in grid.items():
        groups.setdefault(root(i), []).append(i)
    out = [np.array(v, dtype=int) for v in groups.values() if len(v) >= 80]
    out.sort(key=len, reverse=True)
    return out[:4]


def probe(rows, angle_deg, depth_bands, min_gain):
    stats = dict(rois=0, rois_split=0, subregions=0, before85=0, after85=0,
                 best_before=[], best_after=[], gains=[])
    detail = []
    for name, pixels, parsed in rows:
        cloud, sets, up, K, D, scale, mask, material, allow_top = parsed
        stats["rois"] += 1
        edges = (0.20, 0.35) if allow_top else (0.35,)

        # Reference: best geometric support over the existing patches.
        base_best = 0.0
        for kind, ids in sets:
            peak, _, _ = search(cloud[ids], up, edges, keep=6)
            base_best = max(base_best, peak)
        stats["best_before"].append(base_best)
        if base_best >= 0.85:
            stats["before85"] += 1

        samples = np.column_stack([pixels, cloud])
        grid, stride = build_grid(samples)
        nrm = normals(samples, grid, stride)
        parts = split(samples, grid, stride, nrm, angle_deg, depth_bands)
        if len(parts) > 1:
            stats["rois_split"] += 1

        sub_best = 0.0
        for ids in parts:
            stats["subregions"] += 1
            peak, shortlist, _ = search(cloud[ids], up, edges, keep=6)
            sub_best = max(sub_best, peak)
            if peak >= 0.85 and shortlist:
                sup, _ = ray_metrics(cloud, shortlist[0][2], shortlist[0][3], shortlist[0][4])
                sub_best = max(sub_best, float(sup[ids].mean()))
        stats["best_after"].append(sub_best)
        if sub_best >= 0.85:
            stats["after85"] += 1
        gain = sub_best - base_best
        stats["gains"].append(gain)
        if gain > min_gain:
            detail.append(dict(row=name, parts=len(parts), base=round(base_best, 3),
                               split=round(sub_best, 3), gain=round(gain, 3)))
    return stats, detail


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--angles", default="12")
    ap.add_argument("--depth-bands", default="1.5")
    args = ap.parse_args()
    root = Path(args.run)
    rows = load(root)
    print(f"loaded {len(rows)} exported ROIs")
    report = {"rois": len(rows), "trials": []}
    for angle in [float(a) for a in args.angles.split(",")]:
        for db in [float(b) for b in args.depth_bands.split(",")]:
            stats, detail = probe(rows, angle, db, 0.10)
            before = np.array(stats["best_before"])
            after = np.array(stats["best_after"])
            gains = np.array(stats["gains"])
            trial = dict(
                angle_deg=angle, depth_bands=db,
                rois=stats["rois"], rois_split=stats["rois_split"],
                subregions=stats["subregions"],
                before85=stats["before85"], after85=stats["after85"],
                before_median=float(np.median(before)), after_median=float(np.median(after)),
                before_p90=float(np.percentile(before, 90)), after_p90=float(np.percentile(after, 90)),
                gain_mean=float(gains.mean()), gain_positive=int((gains > 0.05).sum()),
                detail=detail[:25],
            )
            report["trials"].append(trial)
            print(json.dumps({k: v for k, v in trial.items() if k != "detail"}, indent=2))
    (root / "s2_probe.json").write_text(json.dumps(report, indent=2) + "\n")
    print("wrote", root / "s2_probe.json")


if __name__ == "__main__":
    main()

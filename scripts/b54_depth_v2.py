"""Organized depth-only proposal generator. All outputs are hypotheses."""
import numpy as np
import cv2


def classify(w, h, edges):
    if edges:
        if edges == ['BOTTOM'] and abs(w-.35) <= .045 and .12 <= h <= .76:
            return 'PARTIAL_TWO_BASE' if h > .395 else 'PARTIAL_BASE'
        return 'PARTIAL'
    if abs(w-.20) <= .035 and abs(h-.20) <= .035:
        return 'TOP_SIZE_ONLY'
    if abs(w-.35) <= .045:
        if abs(h-.35) <= .045:
            return 'BASE_SIZE_ONLY'
        if abs(h-.70) <= .065:
            return 'TWO_BASE_HYPOTHESIS'
    return 'UNKNOWN'


def _shift(a, dy, dx):
    b = np.roll(a, (dy, dx), axis=(0, 1))
    if dy > 0: b[:dy] = np.nan
    if dy < 0: b[dy:] = np.nan
    if dx > 0: b[:, :dx] = np.nan
    if dx < 0: b[:, dx:] = np.nan
    return b


def _normals(p):
    def diff(axis):
        dy, dx = axis
        forward = _shift(p, -dy, -dx)-p
        backward = p-_shift(p, dy, dx)
        valid = lambda a: np.isfinite(a).all(axis=2) & (np.linalg.norm(a, axis=2) < .10)
        return np.where(valid(forward)[..., None], forward,
                        np.where(valid(backward)[..., None], backward, np.nan))
    n = np.cross(diff((0, 1)), diff((1, 0)))
    length = np.linalg.norm(n, axis=2)
    return n / np.where(length > 1e-8, length, np.nan)[..., None]


def planes(z, k, d, up, stride=6, max_planes=8, roi=None):
    up = np.asarray(up, float)
    if up.shape != (3,) or not np.isfinite(up).all() or np.linalg.norm(up) < 1e-8:
        raise ValueError('invalid up vector')
    up = up / np.linalg.norm(up)
    h, w = z.shape
    y, x = np.mgrid[0:h:stride, 0:w:stride]
    zz = z[y, x]
    good = np.isfinite(zz) & (zz >= .35) & (zz <= 4.)
    bounds = roi or (0, 0, w, h)
    good &= (x >= bounds[0]) & (x < bounds[2]) & (y >= bounds[1]) & (y < bounds[3])
    ij = np.argwhere(good)
    if len(ij) < 40:
        return []
    uv = np.column_stack((x[good], y[good])).astype(float)
    rays = cv2.undistortPoints(uv.reshape(-1, 1, 2), k, d).reshape(-1, 2)
    pts = np.column_stack((rays, np.ones(len(rays)))) * zz[good, None]
    finite = np.isfinite(pts).all(axis=1)
    pts, ij = pts[finite], ij[finite]
    pgrid = np.full((*good.shape, 3), np.nan)
    pgrid[tuple(ij.T)] = pts
    normals = _normals(pgrid)[tuple(ij.T)]
    known = np.isfinite(normals).all(axis=1)
    # Reject locally horizontal/steeply tilted surfaces as seeds; no floor strips.
    vertical = known & (np.abs(normals @ up) <= .30)
    rng = np.random.default_rng(42)
    remain = np.arange(len(pts))
    result = []
    for _ in range(max_planes):
        seeds = remain[vertical[remain]]
        if len(seeds) < 40:
            break
        ids = rng.choice(seeds, size=min(64, len(seeds)), replace=False)
        ns = normals[ids] - (normals[ids] @ up)[:, None]*up
        ns /= np.linalg.norm(ns, axis=1)[:, None]
        offsets = np.sum(pts[ids]*ns, axis=1)
        eval_ids = rng.choice(seeds, size=min(2048, len(seeds)), replace=False)
        votes = (np.abs(pts[eval_ids] @ ns.T - offsets) <= .012) & (np.abs(normals[eval_ids] @ ns.T) >= .80)
        n = ns[np.argmax(votes.sum(axis=0))]
        off = offsets[np.argmax(votes.sum(axis=0))]
        fit = seeds[(np.abs(pts[seeds] @ n-off) <= .012) & (np.abs(normals[seeds] @ n) >= .80)]
        if len(fit) < 40:
            break
        center = pts[fit].mean(axis=0)
        q = pts[fit]-center
        q -= (q @ up)[:, None]*up
        _, ev = np.linalg.eigh(q.T @ q)
        axis = ev[:, -1]
        axis -= up*np.dot(axis, up)
        if np.linalg.norm(axis) < 1e-8:
            break
        axis /= np.linalg.norm(axis)
        n = np.cross(axis, up)
        if np.dot(n, center) > 0: n = -n
        # Include uncertain boundary normals only if geometrically on the plane.
        on = np.abs((pts[remain]-center) @ n) <= .014
        compatible = ~known[remain] | (vertical[remain] & (np.abs(normals[remain] @ n) >= .75))
        best = remain[on & compatible]
        if len(best) < 40:
            break
        mask = np.zeros(good.shape, np.uint8)
        mask[tuple(ij[best].T)] = 1
        # One-cell gaps may group coplanar support; synthetic pixels never measured.
        joined = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3,3), np.uint8))
        count, labels = cv2.connectedComponents(joined, connectivity=8)
        labs = labels[tuple(ij[best].T)]
        for label in range(1, count):
            ids = best[labs == label]
            if len(ids) < 40:
                continue
            p = pts[ids]
            a, b = np.percentile(p @ axis, [1, 99])
            lo, hi = np.percentile(p @ up, [1, 99])
            width, height = float(b-a), float(hi-lo)
            if min(width, height) < .09:
                continue
            pixels = ij[ids]*stride
            y0, x0 = pixels.min(axis=0)
            y1, x1 = pixels.max(axis=0)
            edges = [name for name, yes in [('LEFT',x0<=bounds[0]+stride),('RIGHT',x1>=bounds[2]-2*stride),
                     ('TOP',y0<=bounds[1]+stride),('BOTTOM',y1>=bounds[3]-2*stride)] if yes]
            fill = len(ids)/((1+(x1-x0)//stride)*(1+(y1-y0)//stride))
            kind = classify(width,height,edges)
            reason = None
            if width > .48 or height > .95:
                reason = 'OUTSIDE_SINGLE_FACE_MODEL'
            elif fill < .40:
                reason = 'SPARSE_SUPPORT'
            if reason:
                kind = 'REJECTED_REGION'
            fc = center + axis*((a+b)*.5-np.dot(center,axis)) + up*((lo+hi)*.5-np.dot(center,up))
            result.append(dict(width_m=width,height_m=height,clipped=bool(edges),clip_edges=edges,
                hypothesis=kind, reject_reason=reason, points=int(len(ids)),pixel_fill=float(fill),
                bbox_xyxy=[int(x0),int(y0),int(x1),int(y1)],center_m=fc.tolist(),normal=n.tolist(),
                height_lo_m=float(lo),height_hi_m=float(hi),
                plane_median_residual_m=float(np.median(np.abs((p-center) @ n)))))
        remain = remain[~np.isin(remain,best)]
    return result


def towers(regions, up):
    """Group compatible visible face hypotheses; not proof of support or identity."""
    up = np.asarray(up,float); up = up/np.linalg.norm(up)
    options = {'TOP_SIZE_ONLY':(.20,1), 'BASE_SIZE_ONLY':(.35,1),
               'TWO_BASE_HYPOTHESIS':(.35,2),'PARTIAL_BASE':(.35,1),'PARTIAL_TWO_BASE':(.35,2)}
    blocks=[]
    for i,p in enumerate(regions):
        kind=p['hypothesis']
        if kind not in options: continue
        edge,count=options[kind]
        # Bottom image clipping corresponds to lower world height only for near-level views.
        if kind.startswith('PARTIAL') and up[1] > -.95: continue
        c=np.asarray(p['center_m'])-np.asarray(p['normal'])*edge*.5
        c-=up*np.dot(c,up)
        hi=p['height_hi_m']; lo=hi-edge*count if kind.startswith('PARTIAL') else p['height_lo_m']
        # Multiple visible faces of the same proposed volume need not create multiple objects.
        duplicate=next((b for b in blocks if b['edge']==edge and b['count']==count and
                       np.linalg.norm(c-b['center'])<.07 and abs(hi-b['hi'])<.045 and abs(lo-b['lo'])<.065),None)
        if duplicate:
            duplicate['ids'].append(i); duplicate['partial'] |= kind.startswith('PARTIAL'); continue
        blocks.append(dict(edge=edge,count=count,center=c,hi=hi,lo=lo,ids=[i],partial=kind.startswith('PARTIAL')))
    def contact(a,b):
        return a['edge']==.35 and abs(a['hi']-b['lo'])<=.065 and np.linalg.norm(a['center']-b['center'])<=.10
    result=[]; seen=set()
    for i,b in enumerate(blocks):
        if b['edge']==.35 and any(i!=j and contact(b,q) for j,q in enumerate(blocks)): continue
        chain=[i]; ambiguous=False
        while sum(blocks[j]['count'] for j in chain)<3:
            matches=[j for j,q in enumerate(blocks) if j not in chain and contact(q,blocks[chain[-1]])]
            if len(matches)!=1:
                ambiguous=len(matches)>1;break
            j=matches[0]
            if sum(blocks[q]['count'] for q in chain if blocks[q]['edge']==.35)+blocks[j]['count']>2: break
            if sum(contact(blocks[j],q) for k,q in enumerate(blocks) if k!=j)>1:
                ambiguous=True;break
            chain.append(j)
        count=sum(blocks[j]['count'] for j in chain)
        if ambiguous or count<2: continue
        ids=tuple(sorted(k for j in chain for k in blocks[j]['ids']))
        if ids in seen: continue
        seen.add(ids)
        boxes=np.array([regions[k]['bbox_xyxy'] for k in ids])
        has_top=b['edge']==.20
        result.append(dict(layers=count,has_top_size_candidate=has_top,
            hypothesis='THREE_LAYER_HYPOTHESIS' if count==3 and has_top else 'TWO_LAYER_HYPOTHESIS',
            inferred=any(blocks[j]['partial'] or blocks[j]['count']>1 for j in chain),
            region_indices=list(ids),bbox_xyxy=[int(boxes[:,0].min()),int(boxes[:,1].min()),int(boxes[:,2].max()),int(boxes[:,3].max())]))
    return result


def preview(z, regions, groups):
    valid=np.isfinite(z)&(z>0)
    gray=(np.clip(np.where(valid,z,0),0,4)*63.75).astype(np.uint8)
    img=cv2.applyColorMap(255-gray,cv2.COLORMAP_TURBO); img[~valid]=0
    colors={'TOP_SIZE_ONLY':(0,220,255),'BASE_SIZE_ONLY':(70,90,255),'TWO_BASE_HYPOTHESIS':(70,90,255),
            'PARTIAL_BASE':(100,170,255),'PARTIAL_TWO_BASE':(100,170,255)}
    for p in regions:
        kind=p['hypothesis']; col=colors.get(kind)
        if col is None: continue
        x,y,x1,y1=p['bbox_xyxy']; cv2.rectangle(img,(x,y),(x1,y1),col,2)
        label=f"{kind} {p['width_m']*1000:.0f}x{p['height_m']*1000:.0f}"
        cv2.putText(img,label,(x,max(15,y-4)),cv2.FONT_HERSHEY_SIMPLEX,.45,col,1,cv2.LINE_AA)
    for g in groups:
        x,y,x1,y1=g['bbox_xyxy']; col=(255,230,40)
        cv2.rectangle(img,(max(0,x-5),max(0,y-5)),(min(img.shape[1]-1,x1+5),min(img.shape[0]-1,y1+5)),col,2)
        cv2.putText(img,f"T {g['layers']}/3 {'INF' if g['inferred'] else 'CAND'}",(x,max(15,y+18)),cv2.FONT_HERSHEY_SIMPLEX,.55,col,2,cv2.LINE_AA)
    return img

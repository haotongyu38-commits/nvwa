# B123 T2 compatible multi-plane admission

T1 live checker report: 702 frames, 1830 attempted, 1743 plane measured, 176
CAD available, 905 NOT_DOMINANT, errors zero (user supplied aggregate only).
The input cloud already contains mask-filtered samples. Changing its
denominator to mask-filtered points alone is a no-op. Do not infer physical
orthogonality from plane count: three normals with |nz| > .91 cannot be
mutually orthogonal.

T2 keeps the single-plane 85% gate intact. After NOT_DOMINANT, use a
measured shared seam and independently fitted compatible orthogonal planes,
counting unique inlier indices over the original mask cloud. Require >=120
samples and >=80% joint support. A third plane may count only if orthogonal
to both. Existing strict dual-face verification (seam length, transverse
span, raw cloud coverage, silhouette, ambiguity) is reused at native
resolution. No nominal dimension is counted as measured. Keep SIZE_VETO,
clipping, contact, orientation, and existing 21/24 ms deadlines intact.
No T4 scheduling or T3 face-subset/low-point changes yet. This path cannot
recover parallel fragments or missing seams. Added multi-plane reason and
hit counters; T1 failure reason remains NOT_DOMINANT if neither path passes.
A/B with existing B123_FAR_MASK switch. No real-camera or compiled C++ test
performed remotely; synthetic assertions added for genuine two-face views,
parallel planes, duplicate inlier accounting, bad residuals and size veto.
The 20% recovery target remains unverified; compare same scene and distance.

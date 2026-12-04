# B123 mask-plane span experiment (opt-in, shadow only)

Base 4a326ffa9b8c7ae175c6078ec7f45debb47fecc7. No modification to
nearSize, model nominal dimensions, production outline, trackers, PnP,
drawing, action gates or fusion. This is not the archived four-RGB-edge
reconstruction algorithm. No edge search, no PnP corner indexing, and
no class-dependent size used in the estimator.

Motivation: the actual depth inlier boundary may stop before the physical
contact edge. Existing raw extrema/trimmed spans describe observed depth
support, not guaranteed physical lengths. Rectify the actual RGB Seg
contour onto the current independent depth plane using ray-plane
intersection. Estimate each dimension with nine central cross-sections
and medians. Plane normal, offset and raw outline are copied before CAD
refinement. Only original RAW_MASK instances with a dominant plane and
raw outline are attempted. Current strong gates: >=80 inliers, >=90%
dominant support, RMS <=6mm, facing cosine >=.85, untruncated mask,
largest component >=97% contour area, solidity >=.96, at least 7/9
two-crossing sections per direction, MAD <=4mm, and each boundary
extension within [-8,25] mm versus the raw depth extent. Gates are
experimental, not proof of physical visibility. An occluding object or
a systematic Seg error can still bias the estimate. No nominal fill.

u/v follow the depth outline axes, not necessarily image horizontal and
vertical. The side extension order is u-min,u-max,v-min,v-max; positive
means outside the observed depth span. Log candidate results and rejection
reason even when unavailable. Use paired error vs nominal only as a
diagnostic on known test objects; Seg class is NOT independent ground truth.
The statistic script compares exactly the same instance/axis, including
negative improvement if RGB worsens the result. Coverage and reasons
must accompany accuracy. No claim of real accuracy until measured.

Run from nvwa_b123_audit:
```bash
bash scripts/b123.sh build
bash scripts/b123.sh test
python3 scripts/b123_span_stats.py --self-test
B121_TRACKING=1 B123_SHADOW=1 B123_EDGE_SHADOW=1 bash scripts/b123.sh run three
python3 scripts/b123_span_stats.py debug/b54/latest.jsonl.gz
```
The experiment runs in the existing shadow worker only. It adds CPU work;
watch queue full and frame rates. Disable B123_EDGE_SHADOW (default off)
to restore the previous shadow workload. Neither measurement drives UI.

Test 60s with a stationary 350 base on a table, moving camera, and 60s
with a suspended 200 cube. Include close/partially clipped examples to
verify refusal, not to inflate valid coverage. Compare raw depth and
RGB-plane paired P50/P95 errors, valid fraction, and timing. Initial
target for clean frontal valid samples: each axis absolute error P50 <=5mm
and P95 <=10mm, no regression in baseline tracker or throughput.
Only after real matched results consider whether to publish as a new
measurement with provenance; never rewrite legacy raw extent.

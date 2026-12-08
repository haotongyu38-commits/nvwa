# 128test native tile zoom experiment

Remote baseline c403e619 (T1). The local 345654c6e88981478d56c5fb68564b1cb66934eb
was not accessible via GitHub at implementation time. Cherry-pick only the
128test feature commit onto a new LOCAL test branch based on 345654c; do not
replace the newer geometry history with this remote baseline.

B128_ZOOM=off (default), shadow, active. Original 640 engines and confidence
settings unchanged. On every second admitted acquisition, one 640x480 native
tile is selected in a six-tile round robin; no dependence on global detection.
At 1280x720, tile x=0/320/640, y=0/240; same frame image and timestamps.
The existing engine-owning workers infer global first, then local. No new
contexts, no cross-frame mask cache. Additional GPU admission timeout 6 ms
is not a hard bound on execution latency. Preprocessing/decoding costs and
frame age must be measured. Off leaves global inference untouched.

Shadow records candidate counts, full-image boxes, merge decisions, timings
and tile transform on b128/zoom/frame, b128/zoom/pose, b128/zoom/seg inside
the existing trace topic. Active conservatively appends up to two novel
same-class uniquely paired observations before the existing ROI and geometry.
No global candidate is replaced. Box overlap/containment across all classes
blocks additions; no mask-IoU or depth-aware replacement yet. Reject tile
clipping, very large crops, weak red/blue material. These are provisional
prefilters for this experiment, not physical certification. No new geometry
threshold or model weights. Active is BENCH PREVIEW ONLY; do not enable
actuation. Existing preview task fields still follow existing geometry gates;
raw Seg and keypoint topics retain global-only contract. Added candidates
use native image mask and existing ROI keypoint inference.
Limitations: no repair of overlapping false global masks, no depth-aware
tile scheduler, no GT labels or calibrated recall, no hard end-to-end time
guarantee. Test shadow first using same fixed scene, then active if shadow
adds real blocks. Compare close/middle/far and negative background.
Tests added for crop mapping, pixel copy, clipping and containment. Not
compiled or tested with camera on the remote host.

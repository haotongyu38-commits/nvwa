# B123 audit round 2 (shadow only)
Base b123@71c9842ee288716a2f50e811d78e4babff6e9799. First batch T01-T04
diagnostics plus the second-round PnP ambiguity, zero-keypoint and residual
requests. No PnP takeover, IPPE, extra outlier removal, new sampling policy,
normal filtering, size thresholds, top_veto, tracking or action changes.
The new diagnostic strings/collection can affect CPU deadlines; measure
throughput on D455. The sampling audit covers all geometry candidate rows
with assigned indices, including 79/80 admission and skipped raw/derived
masks. Temporary recovery proposals rejected before insertion still use the
existing recovery diagnostics, not a new geometry instance row.

## T01 Reference independence
Keep legacy center and old delta for compatibility. depth_seed_center_mm
is exclusively a successful, non-inferred, unique 200/350 fitLocalCube
on a RAW_MASK before Pose/front/dual/ordered recovery, with same-nominal
delta only. pre_ordered_center_mm may already be influenced by Pose.
The final legacy center records source, Pose index, front/ordered usage,
and dependency (shared or possibly shared vs no keypoint refinement).
Stats separate final reference dependency groups at matching nominal size.
A row can contain an independent depth seed AND a shared final center;
the two estimates are distinct. All paths still share camera/Seg context,
so neither agreement nor independent seed is ground truth.

## T02 Timing
Queue-full/skipped duration = unavailable, never a zero measurement.
entered_solve, entered_opencv, opencv_ms (RANSAC only), instance_eval_ms
(excludes array publish), queue_wait_ms (worker start minus enqueue) separate
phases. Old processed instance rows can provide solve_ms only. All skipped
rows and missing logged instances remain in coverage denominators.
One recording session per input file. Duplicate sequence+row names deduped.
The denominator is observed completed geometry acquisitions, not camera input.

## T03 / round 2
AMBIGUOUS is a successful geometric solution with non-unique absolute yaw.
Four equivalent coordinate frames have equal ideal RMS; report gap and
chosen index, not a material direction. 3-point results never enter solved
statistics. Worst index is original model index prior to sorting residuals,
including RANSAC-rejected outliers. inlier_count is actual RANSAC support;
old inliers remains count within 3 px after refinement.
raw_count is 8 slots of the selected raw ROI anchor, not all 3024 anchors.
after_conf_count counts eligible finite scores before coordinate/duplicate
checks. final_count counts decoded usable corners. No assigned anchor=0.
zero_reason: NO_DETECTION, ROI_MISS, KPT_NOT_DECODED, LOW_CONF; stage and
decode reason distinguish association, batch budget, inference error,
ambiguous anchor and coordinate rejection. Queue skips separately counted.
All metrics include actual per-field sample counts; old logs lack new fields.

Order verification: SHA-256 of the bytes actually deserialized is computed
once at ROI engine load if OpenSSL Crypto is available. A separately pinned
digest plus order manifest must match. Unknown same-name engine continues
production inference but shadow reports KPT_ORDER_UNDEFINED. Do not
automatically trust the current filename or recalculate the expected hash
on every run. Only enroll after verifying the original training provenance:
```bash
mkdir -p ~/.config/nvwa
sha256sum models/b56/r9/r9_cube_kpt8_roi_fp16.engine | cut -d' ' -f1 > ~/.config/nvwa/b123_roi.sha256
```
The manifest is an operator assertion tied to the digest, not proof of
training labels. If missing or Crypto unavailable, report unverified order.

## T04
Sampling audit travels with each actual PhysicalHint or local sample,
rather than integer bbox. Counts distinguish final stride probes, mask
hits, raw valid depth, erosion-valid, post-cap UV, finite undistorted
points and main fit input, plus 4x4 occupied cells. Counts are sampled
aligned pixels, not independent native depth samples. Skipped before
sampling uses unavailable fields. Existing sampling choices unchanged.

## Run and verify
```bash
git fetch origin refs/heads/b123-audit:refs/remotes/origin/b123-audit
git worktree add -b b123-audit /data/workspace/nvwa_b123_audit origin/b123-audit
cd /data/workspace/nvwa_b123_audit
mkdir -p models
ln -s /data/workspace/nvwa_b56/models/b56 models/b56
# Enroll verified ROI engine digest as above (once)
bash scripts/b123.sh build
bash scripts/b123.sh test
python3 scripts/test_b123_shadow_stats.py
B121_TRACKING=1 B123_SHADOW=1 bash scripts/b123.sh run three
python3 scripts/b123_shadow_stats.py debug/b54/latest.jsonl.gz
```
The Python regression fixtures are synthetic: 4 ms + queue skip, all
skipped, shared/independent comparisons, 3-point exclusion, 79/80 same-bbox
records and duplicate log. C++ tests cover loaded digest comparison, bad
corner, timings and ROI decode counters, physical hint sampling propagation.
Full CTest, loaded engine SHA, matched real-scene accuracy and 29-30 Hz
throughput require the user's native environment.

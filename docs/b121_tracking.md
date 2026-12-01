# B121: independent experimental visual stability branch

Base: B56 026b782d96fc7b245167df955e7232b84f2959f9. No model changes. IMU off by default. New tracking opt-in until same-input regression and real camera tests pass.

## Checkout / build

Use a fresh shell. Existing B56 worktree remains unchanged. The remote b121 branch already exists; do not create a different local branch from the old B56 head.

```bash
cd /data/workspace
git clone --branch b121 --single-branch https://github.com/haotongyu38-commits/nvwa.git nvwa_b121
cd nvwa_b121
mkdir -p models
# Prefer copying only the existing engines, or link read-only by convention.
# Do not train/export weights into a linked directory.
test -d /data/workspace/nvwa_b56/models/b56
test -e models/b56 || ln -s /data/workspace/nvwa_b56/models/b56 models/b56
for f in r9_box_detect_cls_fp16.engine r9_box_instance_seg_fp16.engine r9_cube_kpt8_roi_fp16.engine; do
  test -r "models/b56/r9/$f" || exit 1
done
bash scripts/b121.sh build
bash scripts/b121.sh test
```

Alternative (instead of clone):
```bash
cd /data/workspace/nvwa_b56
git fetch origin b121
git worktree add -b b121 /data/workspace/nvwa_b121 origin/b121
```
Then do the model and build steps above in nvwa_b121. No old install underlay.

Baseline: `bash scripts/b121.sh run three`
Experimental: `B121_TRACKING=1 bash scripts/b121.sh run three`
Stop each run before starting the other. Both use IMU off unless explicitly overridden. Do not load FoundationPose in parallel.

## Phase 1 implementation

Independent Eigen implementation inspired by DLR ICG/M3T's model-to-current-observation optimization and robust point-to-plane registration (not copied upstream code or a linked upstream library):
- https://github.com/DLR-RM/3DObjectTracking
- https://www.open3d.org/docs/latest/tutorial/t_pipelines/t_robust_kernel.html
- https://github.com/koide3/small_gicp (future registration comparison)
- https://github.com/NVlabs/FoundationPose (future separate benchmark)

The tracker starts only after existing current B56 common tower CAD passes. At least two matching current physical slots including the middle anchor are required for temporal initialization. Prior velocity prediction is bounded against raw current pose. Up to 3 iterations and up to 160 sampled points per observed slot; robust residuals, eigenspace observability check and raw-current anchoring of unobservable components. A fixed current reference correspondence set is used for evaluation. Per-slot residual, total RMS, raw-pose agreement, projected depth support and free-space veto gates remain separate. At most one solve/frame, start before 22 ms, accept before 28 ms and 5 ms module duration. These are admission/acceptance bounds, not measured P95 or a hard preemptive deadline.

No changes to raw CAD, measured slot IDs, classifier, contact checks, action calculation, or semantic history. The optimized extent is applied only at lower render with matching current source and slot IDs. Failure falls back to original current/semantic B56 rendering. No new green category or action authorization. Current phase cannot recover a completely missing raw chain. It does not yet implement keyframe point-cloud fusion, contour/keypoint joint tracking or background visual odometry.

Symmetry: 24 proper cube basis relabelings are used ONLY to align the uncolored geometric coordinate representative of the 350 mm middle CAD. This is not a physical rotation estimate of the two-tone top; the top action and material axis stay in original current evidence. A future colored pose tracker must use the actual CAD color-preserving subgroup; 4 rotations around its material split normal when that split is a two-half planar coloring. Do not assume these are always rotations around world vertical.

## Evidence contract

- CURRENT_MEASURED: original current independent measured slots; metric_full unchanged.
- TRACKED_FROM_HISTORY: future explicitly separate conditionally tracked state; never metric_full, never execution authority. Existing B56 HELD / history labels remain separate. Phase 1 prior-seeded geometry uses current points and does not add this state.
- UNKNOWN: insufficient evidence; no current action confirmation.
- Existing conditional completion remains separate and never promotes to measured.

## Test / baseline

Known inherited physical CAD test report: one failing test reported by user/other agent; the synthetic occluded-base fixture used a side face too grazing for its own incidence gate. Its x coordinate is corrected in B121 while production gates/assertions are unchanged. This is a source-level fixture fix, NOT a verified all-green CTest result. Run the full test suite and report the actual failing assertion if any.
 
Use `ros2 bag info <local bag directory>` first. Need RGB, aligned depth and corresponding camera_info, original timestamps and QoS. The 19 GB recording is not available to the remote editor. A verified full raw RGB-D replay launcher and time-domain handling are future work; do not play the bag alongside a live camera with the same topics. A JSONL diagnostic log is NOT raw replay data. Do not fabricate baseline.json.

For full rotation segments from ONE recorded run, use:
```bash
python3 scripts/b121_baseline.py /path/to/session*.jsonl.gz --input-id <bag-id> --out baseline.json
python3 scripts/b121_baseline.py /path/to/experimental/session*.jsonl.gz --input-id <bag-id> --out candidate.json --baseline baseline.json
```
The script rejects comparison unless ordered geometry source timestamps match exactly; report dropped frames separately if sequences differ. It reports conditional slot CAD availability, not ground-truth recall, and adjacent display-ID changes, not ground-truth ID switches. Report coverage and missing metrics. GUI rates are on available matching task sequences, not all geometry frames. Strict no-regression warnings may flag noise; repeat same input. Do not use live runs with differing stamps as a matched regression test.

Latest provided B56 IMU-off live sample: camera and geometry ~30 Hz, preprocess 0.77 ms, detect GPU 2.49 ms, seg GPU 2.83 ms, ROI inference wall 1.54 ms, paired wall 9.90 ms, geometry 4.87–5.82 ms, zero geometry expiry/errors at sample time. Concurrent stages cannot be simply summed. Use trace geometry_ms and reported rolling quantiles to measure P50/P95 before enabling tracker. Target module P95 <=5 ms, geometry >=29 Hz. Actual full-pipeline and end-to-end age must be measured, not inferred from these samples.

Stationary camera jitter RMS can be measured around a fixed mean without absolute truth; absolute translation/rotation accuracy requires calibrated camera-to-reference ground truth, e.g. known board pose and surveyed tower position in the same frame. A tape measure alone is a rough reference, not a certified 3 mm benchmark. Moving-camera comparisons require independent pose reference or a repeatable known motion.

Next phases: establish verified replay, per-slot CAD/contour tracking, model-visibility rasterization, multi-keyframe fusion with current-vs-history contract, separate FoundationPose/ICG benchmark. Do not implement all at once.

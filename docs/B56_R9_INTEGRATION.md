# B56 R9 model observation integration

Baseline: b55 ad4f4eb. No geometry thresholds or B55 tracker/UI semantics changed.
Do not merge the unrelated b55 mission/monitor/repair changes into A/C.

Profiles:
- legacy: original configs/bringup/b54_camera.yaml
- r9_det_seg: configs/bringup/b56_r9_det_seg.yaml, no keypoint publication
- r9_three_models: configs/bringup/b56_r9.yaml

Copy the three raw serialized engines and their JSON manifests from the R9 export into models/b56/r9. Keep legacy models unchanged. Validate checksums against the export directory. The ROI preprocessing is based on the original R9 build_r9_cube_keypoints.py and test_r9_three_yolo_live.py: mask bounding box, 1.30 square, ellipse 5x5 dilation, constant 114, RGB /255 CHW, pixel-edge affine for inverse coordinates, pixel-center affine for warp. P0–3 bottom and P4–7 top, proper cyclic yaw; the existing depth-gated ordered CAD refinement handles proper cube symmetries. Color orientation remains separately verified by B55.

Detect raw output 31 channels: existing decoder selects bbox/class, then clears ALL old keypoints. Seg 39 channels + 32 prototypes uses existing runtime. R9 ROI 29 x 3024, FP32 I/O, batch profile 1/4/8, raw trtexec engine. Independent latest-only ROI worker, no GPU/crop work under the paired inference mutex, batches of up to eight matched instances, 20 ms best-effort stage budget (not a hard CUDA preemption deadline). Unmatched instances keep original detection/mask evidence only. No old-keypoint fallback. Only ROI observations with at least 4 valid points published as CuboidKeypoints; individual invalid points have zero confidence. Existing geometry still uses all independent masks/detections and its existing CAD checks. No new RGB-only 6DoF authority.

Build: bash scripts/b54_all_vision.sh build
Run baseline: bash scripts/b54_all_vision.sh run
Run R9: bash scripts/b54_all_vision.sh run configs/bringup/b56_r9.yaml
Run R9 no KPT: bash scripts/b54_all_vision.sh run configs/bringup/b56_r9_det_seg.yaml
Use mode: compare in a separate local config for experimental overlay.
Runtime stats: r9_ready_fps, r9_dropped_total, r9_expired_total, r9_errors_total, r9_matched_total, r9_processed_total, r9_valid_total, r9_batches_total, r9_wall_ms, r9_infer_wall_ms, r9_gpu_wait_ms; per-frame b56/trace/roi when trace enabled.
No hardware benchmark or PT/engine parity claimed. Run ctest -R r9_roi_observation --output-on-failure in build/nvwa_br_tensorrt; inspect actual logs and compare the same acquisition recordings. Static P95 <3 px, smooth P95 <=10 px, fast motion relative error rather than raw box-height gate.

## Independent worktree
Use `bash scripts/b56.sh build`, `test`, and `run three` for the first box-only experiment. `run det-seg` and `run legacy` select matched A/B profiles. For the full Stone/Logo/AprilTag stack use `build-all` and `run-all three` after sourcing the external Isaac/driver overlay; do not use B53/B54 as an underlay. `python3 scripts/b56_import_models.py EXPORT_DIR` checks SHA256 against the source manifest and copies three engines and JSON files without overwriting distinct weights. The legacy model directory is copied separately. CUDA admission is best-effort; no claim of hard real-time or verified GPU throughput.

## First local regression run (user log)
At 1062e5bb: 89/94 tests passed; all six nvwa_br_tensorrt tests passed including R9 ROI. Five nvwa_common failures: display association ambiguity, material checkpoint, material sequence, TR panel projection, tower repair policy. All five test source files and common CMake are identical to b55; no new model calls in these fixtures. Release NDEBUG may erase state-changing assert expressions in three task tests; enable assertions for all common test targets (production flags untouched). Distinguish a translated out-of-image convex panel zone from an invalid collapsed layout; preserve both checks. Reject nearly tied display-only track matches rather than inherit arbitrary old corners. No change to task/repair or TR projection implementation, no weakened tests. Rebuild and run full suite; additional previously disabled assertions may expose pre-existing failures. Hardware and new full test results not yet verified.

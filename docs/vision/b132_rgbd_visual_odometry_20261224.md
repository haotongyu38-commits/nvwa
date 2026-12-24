# B132 RGB-D visual odometry and camera-motion compensation (2026-12-24)

## Input evidence

Debug archive: \`nvwa_b132_debug_20261224_171159_712643.tar.gz\`.

- 1340 geometry frames; 25 complete RGB-D frame samples.
- On sampled complete frames, \`track_reference=OPTICAL_LOCAL\`, \`track_odom_tf_valid=false\`, and \`track_motion_compensation=OPTICAL_LOCAL_NO_FLOW\`.
- Previous per-object LK attempted 1–3 tracks per sampled frame, but \`track_flow_predictions=0\` and \`track_flow_used=0\`.
- 200 mm top at 2.5–3 m: 915/992 candidates had CAD.
- 350 mm class-0 layer at 3–4 m: only 18/231 candidates had CAD; failures included 155 \`NO_VERIFIED_SQUARE\`, 40 \`NO_CAD\`, 17 \`NO_QUAD\`.
- 350 mm class-0 layer at 2.5–3 m: 1889/2077 candidates had CAD, but 164 failed \`NO_VERIFIED_SQUARE\`.
- Class-1 blue blocks at 1.5–2 m had 0/12 CAD, all \`NO_QUAD\`.
- \`tower_display_complete\` was true in 460/1340 geometry frames. Full three-layer current evidence is absent for much of the sequence.

## Changes

- Add global background affine motion from forward/backward LK, RANSAC and spatial-coverage checks; tracked tower boxes are excluded from background features.
- Add RGB-D visual odometry when odom TF is absent. It tracks background features, back-projects with calibrated intrinsics and depth, estimates a 3-D affine RANSAC inlier set, then refits a rigid SE(3) transform with Kabsch. Gates: at least 30 inliers, at least 25% inlier ratio, broad image coverage, RMS <=35 mm, rotation <=0.50 rad, translation <=250 mm.
- Compose the inverse previous-to-current transform into a short-lived visual reference. Hold the last good reference for at most 120 ms across a brief VO dropout; do not recursively integrate failed estimates. Re-anchor after a longer gap.
- Transform preview-box Kalman state into the current image with global affine motion.
- Use local per-object LK first and global background flow as fallback for short-term identity association. During a held visual reference, image flow may maintain identity but cannot become geometry evidence.
- Run the 3-D CAD display Kalman only with fresh reference motion. With held/unavailable reference, show current raw geometry rather than contaminating the 3-D posterior.
- Add diagnostics for visual odometry, global camera flow, and per-track association source.
- Extend the pure C++ tracker regression to verify that source-3 local LK can maintain a world-referenced track during a short visual-odometry hold, while the same moved observation is rejected without that prediction.

## Safety boundary

Motion estimates are used for reference-frame compensation, display filtering and short-term identity association only. They do not create detections, masks, keypoints, CAD corners, depth samples, contact measurements, layer certificates, or execution authorization. No CAD size, independent-evidence, contact, tower-completion, or action gate is relaxed.

## Remaining bottleneck

The next separate optimization should target the 350 mm far-mask square verification and the class-1 blue \`NO_QUAD\` path, using current-frame pose/depth-supported geometry with independent validation rather than simply lowering square/size thresholds.

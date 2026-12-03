# B121 plane occupancy diagnostic

Read-only, under the existing jitter audit flag. The exact point subset
indexed by each fitted plane is snapshotted. No new RANSAC, resampling,
mask modification, nominal dimensions, threshold or tracking changes.
After the render snapshot and the existing border audit, at most eight
faces are processed, with a 1.5 ms start budget and rotating first face.
Copying inliers itself costs time before the snapshot; verify total FPS.

- face_occupancy_grid_N: 256 integer counts, row-major y,x, relative to
  the raw (pre-trim) extrema in the fitted face axes. Empty means no
  sampled inlier, NOT known empty space. Grid normalization can hide
  absolute scale, so consult width/height in face_occupancy_meta_N.
- face_residual_grid_mm_N: per-cell RMS distance to the actual fitted
  plane, '-' for no points. Compare perimeter and interior residuals.
- face_edge_len_mm_N: four independent observed tangential spans in a
  6 mm strip along raw rectangle sides 0..3 (bottom/right/top/left in
  local coordinates); '--' if fewer than two samples. Unlike edges_mm
  these need not be equal on opposite sides. They are observed spans,
  not certified physical edge lengths. Gaps may exist between endpoints.
- face_edge_inlier_support_ratio_N and longest_run_ratio_N: fraction of
  16 occupied edge bins and longest consecutive occupied run, with count.
  The previous face_edge_support_ratio is a separate image-border test.
- Missing inliers, clipped views, perspective sampling, segmentation and
  contamination may all produce nonuniform occupancy. Shape alone does
  not establish plane ownership or exclude calibration errors.

Run python3 scripts/b121_face_grid.py debug/b54/latest.jsonl.gz --class-id 2
or add --out /tmp/b121_faces.jsonl to export every matching face.

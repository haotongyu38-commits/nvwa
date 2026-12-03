# B121 edge-border diagnostic (read-only)

- Enable existing jitter_audit (default in B121 configuration). No new model,
  threshold, sampling, trim, tracking or geometry behavior is introduced.
- After the production snapshot, at most six raw, non-inferred face requests
  are sampled per acquisition; stop starting new requests after 2 ms. Rotate
  starting face with acquisition sequence. Log audit time and skipped faces.
  This is a start budget, not a hard interrupt or measured FPS guarantee.
- Project the actual untrimmed extrema into the aligned RGB-D grid. Along
  each edge sample 12 cross sections, avoiding the corner endpoints, at
  +/-6 px. Use the calibrated ray and the current fitted plane (6 mm
  residual) to distinguish valid depth from same-plane support.
- Mask inset is contiguous same-plane continuation outside the observed
  mask boundary, not proof of object ownership. A coplanar neighbor may
  produce the same result. Depth-hole loss is trailing invalid depth INSIDE
  the mask with same-plane support on the interior end. Valid off-plane
  depth, absent transitions and censored strips are unknown, not zero.
  Width/height estimates sum opposite side medians; they are not corrections.
- face_full_visible=1 is a conservative diagnostic proxy: legacy four
  side/corner support and unclipped projection, >=11/12 supported and
  resolved stations per edge, <=1 consecutive unsupported station, enough
  known mask/hole observations, median inset and hole <=1 px per edge.
  It cannot establish that a rectangular occluder or a same-plane neighbor
  is absent. No claim of physical truth without independent RGB boundary
  or labelled acquisition. Unknown or skipped records cannot pass.
- Run: python3 scripts/b121_edge_audit.py debug/b54/latest.jsonl.gz --out /tmp/b121_edge_audit.json
  Reports raw network nominal groups by color and size, plus accepted-CAD
  groups separately; sorted short/long extents and axis-wise trim loss;
  raw face and per-frame median distributions. Old logs retain proxy stats
  but cannot produce new full-visible samples.

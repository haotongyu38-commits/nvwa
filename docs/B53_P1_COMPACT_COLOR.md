# B53 compact preview and mixed-face color evidence

Operator screenshot on 5a9f055e: geometry ~27 FPS, IPC/Pose/Seg ~30 FPS, diagnostic size veto 348/360 mm, true top face ~200 mm but MIXED_FACE_REQUIRED. Raw count Pose4 Seg7 does not establish seven physical objects; duplicate/mixed masks require same-frame evidence before suppression. No duplicate removal in this change.

Preview labels use short class names, one-pixel anti-aliased outlines and solid background for main text instead of thick strokes. Keypoints show indices for high-confidence only; all scores optional B53_KEYPOINT_SCORES=1. Geometry outlines, crossings and support lines thinner. Raw output unchanged.

Preview-only mixed-face fallback uses perspective rectification, actual instance mask, both red/blue coverage and opposing half dominance; orange-red/cyan hue tolerance, >=75% valid inner face, >=70% combined color, >=15% each, require consistent half assignment. Partial face allowed with three supported sides, two corners and mask; pure face alone never confirms top. Main algorithm remains unchanged. Diagnostic tested-face count and red/blue fractions shown. Thresholds heuristic, no automatic direction for uncertain cases. Size veto, frame freshness, motion authority unchanged. Regression adds shifted colors/partial support and masked-out split. C++ compile/hardware validation pending.

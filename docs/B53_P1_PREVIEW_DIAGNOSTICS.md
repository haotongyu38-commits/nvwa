# B53 P1 preview diagnostic (2026-11-27)

Baseline 664d01c0: real D455 screenshots show near-30 FPS receive/draw and repeated Seg CLIPPED_INSTANCE, cross-class/duplicate-looking candidates, and red/blue bases sometimes labeled top200. These screenshots do not establish quantitative accuracy or root cause of the model's classification.

This change affects only the C++ native preview (SHM and rendered DDS): red base coral, blue base cyan, top200 yellow; same class color for box, text, mask and keypoints. Solid keypoints >=0.5 confidence; hollow otherwise. Mask overlay uses one blend; high-score masks take priority at overlap. Dark outlines improve contrast.

- !X: overlapping Pose candidates of different predicted classes, raw-box IoU >=0.5. X in header counts pairs, not unique objects. This is diagnostic, not identity proof.
- EDGE: raw Pose box extends outside the source image; E counts visible boxes with this condition. Partial visibility is not a blanket rejection.
- S+: at least one same-class Seg bbox overlaps the Pose bbox with IoU >=0.5; S-: no such candidate. This is not a one-to-one association or mask validation. Seg may be absent because of the current strict CLIPPED_INSTANCE policy.
- Render-only changes: no class reassignment, cross-class suppression, coordinate correction, geometry certification, threshold change, or engine changes. Existing Pose/Seg ROS messages remain unchanged. Near-field large-box root cause and the frame-wide Seg rejection remain P1 follow-up tasks.

Host test: rebuild nvwa_br_tensorrt, run scripts/b53_camera.sh, repeat single red/blue/top200, partial out-of-frame, adjacent/stacked cases. Compare IPC/Pose/Seg/Render/GUI_DRAW and PreviewAge against the previous real camera baseline. Save raw frames plus candidates for next-stage PT/TRT comparison. Do not use preview agreement as verified geometry or motion authorization.

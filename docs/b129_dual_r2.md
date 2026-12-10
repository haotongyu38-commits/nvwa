# B129 R2 — bounded dual-face preview
Base: 4facbc5, P2_R1, benchmark_v2 (176 frames).
R1: ordinary CAD 492/855; near 407/576; geometry P95 10.689 ms.
321 dual attempts, four legacy recoveries, zero added scale candidates.
Among 363 ordinary instances without CAD, 350-mm reason:
NO_ORTHOGONAL_PAIR 162, SEAM_LENGTH 78, NOT_ATTEMPTED 48,
MASK_CLIPPED 37, TRANSVERSE_SUPPORT 27, CLOUD_UNEXPLAINED 8,
CLOUD_FOREIGN 3. 350-mm coverage evaluated 13 times, projection zero.
These are diagnostic outcomes, not independent ground-truth objects.

## R2 change
Existing B129_DUAL_SCALE=1 enables R1+R2, default off.
Legacy angle .10, seam +/-25mm, both spans >=30%, legacy coverage remain unchanged.
Only inferred path accepts <=sin(10deg), seam lower edge-(25mm+band),
upper edge+25mm, smaller transverse span >=15%, larger >=edge-25mm.
For the extra .15..sin(10deg) pair range, construct independent preview seams
from the existing measured planes using the original RMS limit, support
strip, shared trimmed interval and five-bin support. Do not modify
MeasuredCuboid or measured size evidence. No new plane extractor.
Band at 2m is 12.8mm, not 19mm. Asymmetric span is a hypothesis, not measurement.
Keep full cloud assigned>=.70, surface>=.85, foreign<=.05;
projection IoU>=.80, mask coverage>=.90, clipping, ambiguity and TOP veto.
New outputs remain inferred/NOT_MEASURED, last display fallback only.
No model, schedule, confidence, shared budget, deadline or certification change.
R2 is not W2 ROI decomposition. No claim that three planes imply merged blocks.

## Replay
Use existing benchmark_v2 and same hashes. Build, run with
B129_DUAL_SCALE=1 B129_SURFACE_AUDIT=0 B128_REPLAY_VIDEO=0
B128_METRIC_RECT=preview B128_ZOOM=off, label P2_R2.
Check 176/176, no authorization, near ordinary CAD >=407/576,
ordinary CAD by distance, P95 <=12ms, no duplicate source, new
scale supported vs drawn separately and per-size gate funnel.
A preview-only change is not expected to directly improve ordinary CAD;
increased inferred counts alone are not evidence of accuracy.
Do not use aggregate silhouette rejection counts alone as a rollback
criterion, since more candidates reaching projection can increase the count.
Check ratios, conflicts and actual geometry.
Synthetic fixtures in test_b128_metric_rect.cpp; compilation not yet verified.
Next: B0 depth connectivity audit, retaining all original ROI evidence;
evaluate surface ownership and distinct physical-object hypotheses before
enabling subregion geometry. R3 scheduling and competing size hypotheses
remain unimplemented. No new recordings needed for R2.

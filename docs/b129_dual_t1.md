# B129 T1 — diagnostics only (R3 prerequisite)
Base 8a8170c2; P2_R2 176 frames, 855 ordinary rows, 201 copied display rows.
492 ordinary CAD, 363 without CAD, near 407/576, geometry P95 10.699 ms.
For the 363 no-CAD ordinary rows at 350mm: 206 visited seams, 206 pair pass,
20 coverage evaluated, zero projection evaluated. 211 visited seams across
all ordinary rows, 183 instances with seams; not 211 new seams.
R2's old last reason is not a histogram. Keep it for compatibility.

No threshold, center, size, model, budget, geometry decision, or output-grade
change. T2, B0, and R3 scheduling not implemented.

Consumer: each visited seam ends in exactly one rejection or acceptance.
accepted_seams is per-hypothesis geometric gate passage, not instance recovery.
Ambiguity is a separate event; an early ambiguity return can leave unvisited
seams. consumer_complete=false also covers admission exits and interrupted
scans. Do not mix gate rejection, instance reason and ambiguity counts.
Producer: count pairs examined by the R2 extension, quality, angle, line,
strip, interval, bins, added, delegated to existing measured angle window.
Delegated is NOT proof that the original measured producer formed a seam.
The original measured producer itself remains unchanged.

Replay label P2_R3_T1; B129_DUAL_SCALE=1 B129_SURFACE_AUDIT=0
B128_REPLAY_VIDEO=0 B128_METRIC_RECT=preview B128_ZOOM=off.
Run python3 scripts/b129_dual_audit.py RUN_DIRECTORY to generate dual_t1_audit.json.
Check exact closure, near CAD >=407/576, ordinary CAD >=492, P95 <=12ms,
176/176 and zero execution authorization. New inferred recovery should remain
zero because this is diagnostics only. Use later T2/B0 to test recovery.
C++ fixtures added; not compiled here.
If size/span rejections dominate, evaluate joint evidence and center placement
before changing gates; never interpret noisy projected spans as guaranteed
lower bounds. If no available seam dominates, investigate surface grouping.
B0 depth components alone cannot split touching coplanar same-color blocks.

# B129 dual-face R1 (separate experiment, not W2a)
Base b4f3cc1 (W5). W5 was not accepted for aggregate BUDGET/CAD;
keep it fixed for this one R1 comparison and revise scheduling in R3.
No W2a code was merged. B129_DUAL_SCALE=1 enables R1, default off.
The existing measured-edge producer already gates seams at rangePlaneRmsFromBand
and abs(dot)<=.15. The consumer used .006 and .10. R1 uses
2*rangeDepthBand(anchor.z()) for new proposals only, not upstream changes.
Actual band is 6mm at 1m, 12.8mm at 2m, capped at 24mm.
Because the producer is already stricter, 2*band is not evidence of new
measurable plane support. Preserve original .025 seam, .10 dot,
transverse support, .90 mask coverage, .80 IoU, clipping and ambiguity gates.
No changes to size veto or material-mask call sites.

Coverage: assigned = envelope points / original ROI, require >=.70;
surface = surface-band points / envelope points, require >=.85;
foreign = interior points / original ROI, require <=.05, using the existing
metric-rectangle interior predicate. Assigned does NOT mean RANSAC ownership.
Full cloud remains in the collision test; no point removal.
Legacy two attempts and fixed-mm acceptance retain their old grade.
R1 expands the dual candidate cap to four (separate from unchanged
Far Mask + Metric Rect shared cap of four). Added hypotheses are
inferred=true, NOT_MEASURED; defer until existing measured/recovery paths
finish and only fill an empty cube slot. No ordered PnP/refinement or
certification on newly accepted hypotheses. Preserve 21/24ms deadlines.
No claim of increased ordinary measured CAD; report preview separately.
No new models, dependencies, or replay infrastructure.

Frame: b129_dual_scale_enabled, dual_face_attempts,
dual_face_recovered (legacy), dual_face_scale_supported/drawn (new).
Instance: dual_face_admission, dual_face_350/200,
dual_face_scale_supported/preview, physical_source=B129_DUAL_SCALE_PREVIEW.
Per-size audit: seams, angle/rms/support rejects, pair pass, coverage and
projection evaluated counts; band and coverage metrics are from the last
evaluated relevant stage, NOT necessarily the final accepted seam.
These distinguish no supported seam, pair rejection, and budget denial.
Use P2_R1 vs P2_W5 same dataset, audit/video off for performance.
Check near ordinary CAD >=407/576, 176/176 frames, P95 <=12ms, auth=0,
no duplicate sources, and report inferred output separately.
Round 2 (seam/angle/transverse), Round 3 (evidence order), TOP veto, W1/W4
are not implemented in this commit.

# C desktop acceptance (C-F01)
Only MID360 and D455. No chassis, Nav2, manipulator, or TR.
- L1 concurrent: actual RGB/depth/IMU/raw LIO/lidar streams plus B54 runtime verifier; transport only.
- L2 live fusion: L1 + calibrated fixed rig, >=30 observed RGB headers, >=90% live bounded coverage, actual observed target transformations, healthy end, P95 wait <=150 ms. These are provisional desktop engineering gates, not physical precision guarantees.
- L3 spatial accuracy: independent measured reference, residuals, repeatability, real rig identity, clock and gravity tests. No automatic PASS based on topics or simulation.
A missing calibration is NOT_RUN for L2/L3. A failed L2 does not erase L1 or B54 local observations.

L1 requires sustained measured stream rates and window overlap (see C_JOINT_INTEGRATION.md), not a few samples. L2 result is LIVE only; run the selected --level. Thresholds are provisional desktop gates.

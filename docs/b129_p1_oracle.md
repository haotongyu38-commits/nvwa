# P1 — fixed-size cuboid feasibility, independent of FaceOutline
B0 ACTIVE 4092c33: 176 frames, 70 attempted ROIs, 149 local fits,
37 proposed cells, 21 rejected groups, zero queued/retained, 492/855
ordinary CAD, P95 10.736ms. Candidate counts and rejected-group counts
are different units. Stop depth component tuning and freeze T2.
The B0 log archive has no XYZ cloud, exact patch membership or masks;
the original recording is on the robot, not in this archive.
No actual oracle rate has been measured by the remote agent.

## Capture
One diagnostic-only build and replay, no new recording:
B129_DUAL_SCALE=1 B129_DUAL_JOINT=1 B129_ROI_SPLIT=1
B129_ORACLE_EXPORT=1 B129_SURFACE_AUDIT=0 B128_REPLAY_VIDEO=0
B128_METRIC_RECT=preview B128_ZOOM=off
benchmark_v2 --label P2_P1_CAPTURE.
Opt-in B0 export writes current samples with pixel coords, exact
attempted local index sets, K/D, projection scales, gravity assumption,
original pipeline small-mask and red/blue material mask RLE.
Does not export full native depth outside ROI or claim ground-truth gravity.
Mark timing non-comparable; additional serialization may change admission.
Compare frame/instance and attempted-fit counts against original B0;
identical keys/counts are not proof that the original patch indices
were identical, because old logs did not include those indices.

## Independent solver
python3 scripts/b129_p1_oracle.py --self-test
python3 scripts/b129_p1_oracle.py RUN --baseline B0_RUN
NumPy and cv2 only. No ROS/GPU/FaceOutline. Finite 0..85deg yaw at
5deg steps plus plane-normal yaw seed; 90deg is symmetric for cube
geometry only, not two-colour top orientation.
Use both fixed sizes subject to original top veto; axis-coordinate
quantile boundaries and interior grid include physically possible centers
behind observed faces, not merely centers inside a thin patch AABB.
Search each exact attempted set plus whole ROI (separate denominator).
Rank camera-facing supports, keep diverse shortlist per size, verify
first ray intersection, full ROI foreign and free-space conflicts,
2D face support spread, original mask and material projection.
Greedy non-overlapping multi-cube set, require at least 20 new supported
points per cube; report individual parent IoU, union IoU, coverage and
near-equal competing hypotheses. No cross-ROI dedup against existing CAD
in offline solver. No individual ground truth; parent IoU is not object
IoU in merged ROI. Nothing enters tracking or execution.
Report p1_oracle.json: geometric85 (coarse mathematical shell), visible85
(shortlist visible ray agreement), cloud85 (also full cloud constraints),
validated85 (also mask/material), partial_valid (local cube may explain
a subset of a merged patch), plus selected candidates and ambiguity.
149 attempted sets are the target denominator, not independent objects.
If credible validated or multi-cell hypotheses are found, use these
to design bounded production proposal/scoring and evaluate on separate
data. If evidence is low, inspect cause and move to model/data rather than
tune existing gates. A finite grid and shortlist cannot prove impossibility.
No IMU/TF in benchmark, use the pipeline level/gravity assumption only.
Self-test is supplied, not run here; C++ not compiled remotely.
Reference: CubeSLAM https://github.com/shichaoy/cube_slam, proposal/scoring
concept, not direct code reuse or claim of algorithm equivalence.

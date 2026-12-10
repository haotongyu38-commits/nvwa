# B129 T2 — joint size and center preview
Base f93b05c, P2_R3_T1, 176/176 frames, 855 ordinary rows,
492 ordinary CAD, 407/576 near CAD, geometry P95 10.682ms.
Audit closes: 258 rejected seams across the two size hypotheses in 363
no-CAD rows. 181 length, 54 transverse, 17 unexplained, 5 foreign,
1 silhouette. 179 distinct ordinary instances have a seam for either
size; all 49 of the 200mm rows are contained in the 350mm set.
This is current opportunity, not a physical recall ceiling or proof
that the other 184 have no viable surfaces (admission also matters).

Enable B129_DUAL_SCALE=1 B129_DUAL_JOINT=1; default joint off.
Do not change old measured or R2 supported seed geometry.
Joint fallback uses max extent >= edge-max(30mm,2*band), two
extents >= edge-max(60mm,3*band), all <= edge+25mm,
seam >=40mm and both transverse supports >=15% edge.
Existing transverse strip/quantile/bins remain. No angle relaxation.
Fit median observed plane offsets within band; derive along-edge
feasible interval from both planes' trimmed support and measured
seam endpoints, bounded within half edge of the seam midpoint.
Evaluate at most five distinct centers; prioritize independent
hard-gate passage, then full cloud coverage, selected-face support
and foreign penalty. Project only selected center. No claim of a
global optimum; failure may still reflect an ambiguous/wrong pair.
Keep original full ROI denominators: assigned>=.70, surface>=.85,
foreign<=.05; selected face min support>=.85 for new joint candidates.
Record union of the two inlier ownership sets separately, not
interchangeable with spatial assigned or all-plane unassigned share.
Keep silhouette, clipping, ambiguity, top veto, all budget and
deadline checks, output inferred/NOT_MEASURED only.
No new models, no scheduling or task certification changes.

Run benchmark_v2 with label P2_R3_T2, same data/model/config hashes,
B129_DUAL_SCALE=1 B129_DUAL_JOINT=1 B129_SURFACE_AUDIT=0
B128_REPLAY_VIDEO=0 B128_METRIC_RECT=preview B128_ZOOM=off.
Run scripts/b129_dual_audit.py on output. Verify closure and bounded
search, 176/176, ordinary CAD and near CAD not below T1, zero auth,
P95<=12ms. Evaluate joint_accepted, supported and drawn separately;
accepted seams do not equal accepted physical objects.
If no joint_accepted or no new supported/drawn, stop dual tuning
and implement B0 surface/ROI grouping audit. If there is improvement,
inspect actual geometry before enabling anything beyond preview.
Added synthetic fixtures; C++ build not performed in remote environment.

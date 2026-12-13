# B131 far recovery audit, 2026-12-13

Baseline 97e0f87. Re-read both supplied captures, not ground-truth accuracy.

| capture | geometry frames | candidates | planes | CAD incl coast | non-coast CAD | complete samples |
|---|---:|---:|---:|---:|---:|---:|
| 13:38 | 3819 | 6144 | 5976 | 2813 | 2334 | 15 |
| 16:02 | 1182 | 2654 | 2606 | 2070 | 1541 | 15 |

16:02 blue at 2.5–3 m: 57/150 CAD including 49 coast; 8/150 non-coast. 93 without CAD: NO_QUAD 58 (MASK_IOU), SIZE_VETO 20, NO_VERIFIED_SQUARE 15. The remaining 35 cases have 350 mm failures ORTHO=18, EDGE_LENGTH=17. Class2 <2m: 0/118 CAD; SIZE_VETO 51, CLIPPED 35, NO_CAD 29, NO_QUAD 3. Size details: OVERSIZE_REGION 53, SUPPORTED_SPAN_GT_260MM 3, MULTI_PLANE_OUTLINE_GT_260MM 1, NO_SIZE_CONFLICT 61. Do not weaken the size veto or assume these are true tops without annotation.

Proposal events (frames): 16:02 RAW_TALL 128, MATERIAL_EXPLORATION 118, NO_ELIGIBLE_TALL_MASK 855, NO_SEG 80, missing 1. 13:38 RAW_TALL 166, MATERIAL_EXPLORATION 33, NO_ELIGIBLE_TALL_MASK 2540, NO_SEG 1078, missing 2. Both console logs contain zero b54_geo summaries. The ordinary dual mode does not start the independent DSU worker; log level was already INFO_THROTTLE. The main CAD pipeline is neural-mask based, not DSU-based.

Same-input mask admission check (Python reproduction of C++ sampling/selection thresholds, not full CAD replay): 13:38 15 complete frames/38 masks, baseline 7 selected frames/7 candidates, lowering coherence to .60 beyond 2m: 7/7, additionally ratio 1.05 beyond 2.5m: 7/7. 16:02 15 frames/30 masks: also 7/7, 7/7, 7/7. No gain on available samples. The archives contain no raw low-confidence logits or native PT weights. Retain .70 and 1.12.

## Changes
- b54_geometry.hpp: remove nominal split into two non-inferred blocks; merged patch stays inferred. Range summary counts classified patches, not raw components; unchanged DSU and size thresholds.
- b54_live_node.cpp: fix dangling else; log the worker startup mode; optional geometry_diagnostics parameter, default off.
- b53_camera.sh: B54_GEO_DIAGNOSTICS=1 opts into the independent worker without selecting the experimental view. Normal mode unchanged.
- b131_audit.py: separate frame proposal counters and post-plane/no-plane missing CAD, preserve coast vs non-coast.
- tests: assertions for inferred merges and coast-versus-failure accounting.

## Limits
No full ROS/TRT build or hardware A/B executed here. No unverified changes to physical gates, stack policy, tracker, DSU threshold, class2 acceptance or global confidence. Low-confidence crop decoder implemented in the follow-up commit as an opt-in experiment; same-input logits/weights validation remains outstanding. Native PT comparison blocked by unavailable weights. No hardware pass or recall gain claimed. No upstream, TR, or legacy changes.

## Isolated proposal follow-up
- B131_LOW_CONF_PROPOSALS=1 enables a second CPU decode of the same raw Seg tensors: [.30, global threshold), class 0/1, tall unclipped boxes, at most four masks. Existing global .50 decode, TRT binding contract, physical gates and raw outputs are unchanged.
- The ordinary current RGB-D target has priority; only a failed global selection may use the secondary candidate, and it may schedule a crop but never masquerade as a global parent index. Native independent local recovery still applies its normal evidence gates. No additional inference model or thread.
- Per-frame proposal status, count and decode duration go into frames.csv. Added C++ decoder isolation regression to CMake and check. Default OFF pending same-input end-to-end evidence. No hardware or build pass claimed.

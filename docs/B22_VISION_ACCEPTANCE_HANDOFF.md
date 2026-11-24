# B22 B-line software acceptance / handoff (draft, 2026-11-24)

## Scope and gate
B21 is the diagnostic vision chain, not motor permission. Keep C++17 ROS 2 Humble, the single nvwa_common, PnP + RANSAC planes + three-plane corners + 2D/3D refinement. No A branch changes, no serial layout or firmware assumptions. B22 is not complete until exact PR head fast and full ROS jobs pass and A's integration can be audited. No physical measurements are implied.

| Task | Real nodes under rendered-depth test | Still synthetic |
|---|---|---|
| BUILD_TOWER | clearance, evidence gate, finished reference builder, material adapter | upstream cuboid pose/color, selected plan, controller, field |
| TRANSFER | clearance, material adapter | cuboid pose/class, selected plan, controller, target region |
| COLLECT_MUSTIKA | mustika pose sphere fitter and placement producer, mustika shadow | detector box, selected plan, controller, target region |
| REPAIR_TOWER | clearance, evidence gate, verifier, monitor, world state, flip shadow | color, cuboid pose, selected plan, static grasp candidate, controller, field |

Run from a sourced built Humble workspace (hardware disconnected):
```bash
bash scripts/test_fast_core.sh
bash scripts/test_fast_geometry.sh
colcon build --event-handlers console_direct+
source install/setup.bash
colcon test --packages-select nvwa_common --event-handlers console_direct+
colcon test-result --verbose
python3 scripts/test_main_mission_integration.py --generated
python3 scripts/test_material_recovery_integration.py
python3 scripts/test_rendered_build_integration.py
python3 scripts/test_rendered_build_integration.py --transfer
python3 scripts/test_rendered_mustika_integration.py
```

## Diagnostic launch controls
br_camera_vision.launch.xml: enable_world and measured regions required for tower/transfer clearance; transfer_regions_yaml empty means transfer evidence disabled. enable_mustika_placement_evidence defaults false and requires enable_mustika plus measured radius and calibrated RGB-D. Never remap diagnostic results to actuation. Reference publication remains false by default. The separate transfer region requires reviewed support plane (min z), explicit map bounds and target IDs; no field defaults.

## Remaining acceptance blockers
- Exact head full ROS CI and latest fast CI: pending at time of writing. Earlier 21dbf9a1 fast core and geometry passed, not full ROS.
- R8 detector model and real RGB-D input, real intrinsics/extrinsics and acquisition synchronization, two-camera visibility coverage, real occlusion/pose error and TensorRT FP16 performance are UNKNOWN. TR OpenVINO and actual BR/TR hardware timing need independent measurement.
- Real official site geometry/rules, destination bounds and measured grasp calibration remain unverified. Source ID copied from selection is not physical identity; no proof of pre-placement emptiness; sampled free space is not continuous clearance.
- ACQUIRE/ALIGN binding and manipulation feedback in these tests are fixtures. Real MEIC pixel error, possession, safe stop/release, operation identity, feedback TTL, controller ownership and task authorization belong to the A/C integration and hardware acceptance; no new wire protocol.
- Recovery advice is diagnostic only. No automatic HOLD release or resume. Do not declare whole-robot acceptance from synthetic tests.

Review PR #2 and CI on the exact commit; merge only after green and compatible A changes. Then audit shared interfaces together before C01-C10.

## 35 cm level-camera constraint (operator approximate height)
The head/wrist view directions and mounting transforms are not measured. The four horizontal viewpoints were a synthetic regression, not four cameras or a robot orbit requirement. New level 0.35 m regression uses two fixed simulated viewpoints, a deliberately complementary 0/135 degree pair, and a close 0/45 degree pair. The latter and a taller two-base-plus-top scene remain fail-closed when samples are unseen. Do not use these synthetic angles, distance (1.2 m), intrinsics, or region as real calibration. The positive ROS fixture alternates two complementary views; the independent four-view geometry stress test stays. Real camera hub is priority-selected, not guaranteed fair dual delivery; per-frame caches prevent late results from using the wrong camera calibration, but actual routing, visibility, calibration, and coverage remain acceptance blockers. No extra camera, forced orbit, independent wrist rotation, or altered safety thresholds are assumed. A measured accessible pair may be sufficient or insufficient; otherwise retain UNKNOWN and stop task progression pending a safe feasible observation strategy.

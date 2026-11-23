# Preliminary read-only migration audit
Source nvwa_meic (also called nvwa_vision): mature C++17 ROS2 facts, TTL, UNKNOWN states, event derivation, color/depth ROI geometry, cuboid edge models, MEIC LOGO servo, many tests and diagnostics.
Source nvwa_update r8: RGB-D capture/verification, 3-class 8-keypoint YOLO pose, candidate PnP with symmetry/depth crosscheck, 30-structure taxonomy and validation tests.
New code should reuse R7 factual correctness and R8 modern detection; compare both against real captures before deleting either.
Documented old failures (not newly reproduced): Azure Kinect low frame rates, old tracker timestamp freezing (previously fixed), image ROI candidates incorrectly accepting banners (geometry gate now exists), old serial/velocity paths potentially mixing Nav2 and vision, fake_vel_transform historical nonzero spin overlay and duplicate cmd_vel producers.
V3 rules audit available in nvwa_meic/docs/audit/rules_v3_diff.md; this reference requires direct original PDF recheck before running hardware. Original R8 keypoint model origin is bottom-center, 350mm blocks / 200mm top; not cuboid center.
Remaining: full source-level audit, real hardware data, official 34-type mapping, controller protocol, field map dimensions, measured camera extrinsics.

# World to task candidate integration

br_mission_candidate_gate consumes /br/world/eight_towers, /br/localization/health and /br/diagnostics/mission_estimates. Outputs /br/diagnostics/mission_candidates to the existing main mission shadow. Only confirmed unresolved top-flip opportunities are supported. Each estimate identity must match repair:<site>:<reference_version>:<change_event_version>:<FLIP_90_CANDIDATE or FLIP_180_CANDIDATE>. Estimates must be current, match the exact world revision and contain externally approved scores, time estimates, legality, reachability and hardware readiness. The gate cannot derive these from image detections. No build/transfer/Mustika candidates are fabricated. No production actuator or navigation publication. Default disabled.

ros2 launch nvwa_br_world_state br_mission_candidate_gate.launch.xml enable_shadow:=true

Do not publish external candidates directly to the same output topic when testing this gate. A production estimate producer and task adapters remain pending. A new confirmed anomaly has a distinct event identity even if its reference is unchanged. An unknown observation, recovered tower, structure change or stale estimate cannot create a flip candidate.

CI run 45382017575 at 26909a46: 19 ROS packages built; 34 C++ tests, 2 failed. Fixed TowerRegistry gap reset on observe (not completeVerified) and corrected an out-of-order simulated clock in build reference test. Strict post-completion evidence/clock checks unchanged.

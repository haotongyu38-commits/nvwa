# Navigation design, no pre-scanned pointcloud map
1. Build measured scene geometry from permitted official V3 plan. Field YAML requires actual map bounds, elevation, free/occupied polygons, ramps, step lines, tower sites and anchor objects.
2. Generator tools/generate_field_map.py writes Nav2 PGM and map-server YAML, refuses missing dimensions. YAML is NOT a real map yet.
3. Localizer: MID360 Point-LIO provides odom->base continuous. Field features may be plane, line, ramp, step edge, cylinder, visually detected fixed zone. Each measurement provides only observable constraints. Association and joint SE(3) estimator still to implement.
4. Current common/localization.py implements **only full SE2 pose from at least two CORRESPONDED distinct points**. It cannot solve a general 3D multi-feature SLAM problem. Do not feed a lone plane or cylinder to the SE2 full-pose solver.
5. Multi-feature map->odom correction should be gated by residual and matrix rank. Reject uncertain associations or keep multiple hypotheses. If LOST, stop global motion and request observation recovery.
6. Nav2 global planner uses field prior and allowed topological corridor; local obstacle and elevation costmaps use live MID360, safety footprint and step hazards. Navigation ends at an observation waypoint, then relative RGB-D geometry + visual servo takes control.
7. Source old PB2025 navigation code only after auditing historical competing velocity publisher and hidden 3.14rad/s spin offset. One physical velocity outlet is mandatory.

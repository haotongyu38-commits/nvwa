# B53 P1 corner and candidate quality (2026-11-27)

Operator screenshot: E4 C0 F39/30, Geo27 FPS, top face 207 mm, UP_AXIS_UNCERTAIN with R.57 B.42, one unassociated raw top, extra candidates. No evidence that three physical faces are visible; C0 is not a renderer bug.

White diamonds remain exclusively locally supported triple-plane intersections. Solve the three-plane system directly with orthogonality, determinant, residual and local support gates; C=drawn/triples. New white square Q is a two-face boundary endpoint estimate, requiring two supported face corners to agree near an observed seam endpoint; not a triple measurement or a CAD corner. Purple crosses and raw colored points unchanged. No hidden-face hallucination.

Geometry-only same-class duplicate removal requires high bbox and bidirectional sampled mask overlap; cross-class ambiguity retained. Background preview rejection only for adequately illuminated masks with <15% red/blue hue support. Dark masks are not rejected from color alone. Rejected/unassociated top candidates remain unresolved, never authorize a unique remaining top by hiding evidence. Counters Dup/Bg/Q/T on sidebar. Raw Pose/Seg messages and upper detections unchanged.

Local preview direction fallback tolerates up to 15 degrees relative to assumed level (previous main API 5 degrees); actual angular deviation shown, nominal flip only, marked ~level. Strict main API unchanged. No calibrated gravity or motion authority. Full ROS build, real camera tests, accuracy and throughput pending. Thresholds heuristic, not physical acceptance limits. Additional synthetic fixtures in test_measured_cuboid_edges.cpp, test_preview_top_orientation.cpp, test_preview_instance_quality.cpp; not executed remotely.

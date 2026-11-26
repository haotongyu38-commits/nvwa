# NVWA BR
Fully autonomous, one onboard computer; **both RGB-D cameras on BR**.
Responsibilities: YOLO11-Pose three-class tower / eight keypoints, depth plane-line-corner fusion, BoT-SORT/ByteTrack, persistent tower ID, MEIC LOGO PnP fine docking, known-radius ball fit, visual tower-change events, Point-LIO + terrain + geometric field localization, Nav2 and behavior-tree operations.
Interfaces to wheels/manipulator are **requests**; electrical team owns low-level control.
Reference future package layout:
- perception/{tower_pose,depth_geometry,meic_logo,stone,top_orientation}
- world/{tower_registry,tower_tf,tower_change_monitor}
- localization/{point_lio_adapter,field_features,map_odom}
- navigation/{field_prior,terrain_costmap,nav2,docking}
- mission/{mission_bt,interrupt_dispatcher,checkpoint,repair,recovery,ball_pick,ball_place}
- bridge/{velocity_arbiter,operation_actions}

**MEIC LOGO IPPE PnP (BR only):** `nvwa_br_meic_logo` consumes BR-side camera observations of the MEIC LOGO mounted on TR. Never run this algorithm on TR.

**TR passive visual observation (BR only):** `nvwa_br_tr_observer` decodes a stable inventory-only AprilTag label from the existing BR AprilTag stream. It is advisory, has no physical-inventory authority, and publishes no task or actuator command. Four-zone LED HSV observation and fixed-tag relative pose remain separate acceptance-gated tasks. See `../docs/V6_VISUAL_COORDINATION_TASK.md`.

# Architecture V6 — NVWA
## Hardware
TR: single computer, RC manual, optionally one USB/industrial RGB camera for independent driver assistance. The MEIC LOGO marker is mounted on TR but **pose estimation runs solely on BR**. No TR-side Logo PnP.
BR: separate computer, Azure Kinect main RGB-D camera, RealSense D455 secondary RGB-D camera, Livox MID360. Optional second LiDAR only if needed. No radio/network/DDS link between TR and BR; BR may passively observe visible TR light/QR state as an environmental cue, without commands or task authority.
## Perception
YOLO11-Pose 3 classes red350/blue350/top200 and 8 ordered image corners -> candidate PnP -> depth ROI -> RANSAC planes -> pairwise intersections as real 3D edges -> edge/triple-plane corners -> associate YOLO corners to CAD model and observed geometry -> robust SE(3) optimization with uncertainty. Never invent occluded points as measurements. Ball: detect+known sphere radius/depth point fitting. BR MEIC LOGO: calibrated corners and planar IPPE pose from BR camera observing TR marker, not image center alone.
## Tracking and tower state
BoT-SORT/ByteTrack for short-lived tracks; 3D spatial association with eight fixed tower sites for persistent IDs. Parse bottom-up layers and tower top semantics using verified 34-type lookup; R8 taxonomy is currently 30 and must be reconciled. Completed tower reference in registry; site static frame plus live observed frame. Re-observe and compare structure/pose/top with hysteresis, provenance and uncertainty.
## Navigation
Map prior from verified official field geometry, generated PGM, elevation, lane topology; not prerecorded PCD. Point-LIO odom -> base_link continuous. Map->odom belongs to one field localizer comparing live planes, slopes, steps, edges, pillars, corners with fixed semantic prior; rank-check observability, reject ambiguous matches. Nav2 + rolling local costmap + terrain barriers. Global navigation to observation waypoint, visual servo for actual near-field work.
## Tasks and interrupts
Mission BT: transfer, eight towers aligned/misaligned, top flip, ball pickup/placement, recovery. Tower change event -> dedupe/confirm -> priority scheduler -> cancel action and await zero/hold -> checkpoint -> repair route/verify -> replan original task. Safety events highest priority.
## ROS safety boundary
One publisher to physical velocity bridge; Nav2 and vision command ownership arbitration. Remote control always wins for TR. Software hold is not hardware e-stop.

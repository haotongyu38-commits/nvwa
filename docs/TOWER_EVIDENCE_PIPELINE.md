# Eight-tower full evidence chain and non-negotiable trust boundaries

## Node chain
geometry / real RGB-D → /br/vision/full_tower_layers (TowerLayerEvidenceArray)
→ nvwa_br_evidence/br_evidence_gate → /br/world/tower_verification_evidence
→ nvwa_br_verifier (verified rulebook, multiple frames and reference-aware anomaly checks)
→ /br/tower/observed → nvwa_br_monitor → /br/tower/events
→ nvwa_br_mission → repair BT → measured lower-controller feedback.

The input MUST originate from calibrated camera-to-map TF + actual measured 3D faces, layer centers and complete visibility. This new gate does **not** manufacture layer measurements from YOLO bounding boxes; the current /br/world/tower_candidates topic remains unverified and must NOT be directly relayed into full_tower_layers. A future C++ layer extractor/geometry optimizer must produce this message from measured depth/pose/segmentation. The gate cannot certify that its input booleans are honest; restrict publisher authority and test with rosbag ground truth.

Geometry screening: 350 mm red/blue blocks, 200 mm top, bottom-to-top sequence, expected vertical center spacing, conservative footprint overlap, class confidence >0.8, reprojection <=4 px, measured aligned RGBD depth, complete face observation, site ID 1..8, map TF, top normal and **actual pure-color upward face** (RED_UP/BLUE_UP). The conservative projection assumes approximately axis-aligned blocks; not a full stability or collision proof. Any missing evidence causes no verified publication.

A key safety correction: old /br/vision/top_face_observations currently reports RED_LEFT / RED_RIGHT on the observed top and DOES NOT automatically prove that the pure RED or BLUE side is facing upward. Do not rewrite it as RED_UP without a separate physical normal/face observation. Official V3 rule definitions must be transcribed into field/tower_rules.template.yaml and verified; the default rulebook refuses startup.

Finished tower baseline: /br/tower/finished_reference requires a real operation completion and independent post-action verification. It is not fabricated by seeing candidate layers. A top reversal can be classified against a verified baseline only when all layers and top-up color have been measured reliably.

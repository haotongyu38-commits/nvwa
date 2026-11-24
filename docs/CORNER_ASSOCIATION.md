# C++ global 2D/3D corner association
Source: nvwa_common/include/nvwa_common/corner_matcher.hpp
The output of visible plane intersections is an unordered collection of 3D camera-frame observed corners. YOLO11-Pose has eight stable 2D vertex labels, and initial PnP supplies an approximate CAD pose.
This module computes costs for each observed camera-space corner ↔ each CAD vertex index, using 3D displacement and 2D projected displacement plus a confidence gate, then finds the minimum-cost ONE-TO-ONE assignment with 8-bitmask dynamic programming (at most eight observed corners).
No arbitrary greedy nearest-point matching. For 90-degree cube symmetries, run distinct symmetry-consistent PnP hypothesis sets then compare total costs; without a semantic frame anchor do not claim absolute yaw.
Use returned associations to construct CornerMeasurement array and refinePose() in pose_fusion.hpp. Unmeasured occluded cube corners may contribute as 2D YOLO observations but must NOT be tagged measured depth corners.
This is an algorithm kernel with synthetic tests; live camera association still needs depth alignment, ROI segmentation and sensor timestamp validation.

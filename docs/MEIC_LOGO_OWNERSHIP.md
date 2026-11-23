# MEIC LOGO 模块归属 (2026-11-23)
MEIC LOGO 贴在 TR，**由 BR 摄像头观测并在 BR 小电脑上运行** `nvwa_br_meic_logo` 进行平面 IPPE PnP 估计。输出是相机光学坐标系中的 `camera <- logo` 位姿；之后经观测时间戳查询 tf2 `base_link <- camera` 用于 BR 视觉精对齐。绝不错误地认为是 TR 主动提供位姿，也不通过 TR/BR 通信共享检测数据。
Inputs: /br/camera/camera_info, /br/vision/meic_logo_corners (nvwa_interfaces/msg/LogoCorners)
Output: /br/vision/meic_logo_pose (PoseWithCovarianceStamped)
Only 4 physical corresponded corners, calibrated physical dimensions and reliable PnP candidates produce a pose. If IPPE two solutions ambiguous, reject. No motor commands published by this package.
IMPORTANT: current logo corner detector and true camera remapping/TF transform are not yet wired; camera topic in code is provisional and must be remapped to whichever BR RGB camera sees the logo. Dimensions default to zero, so node safely outputs nothing until calibrated.

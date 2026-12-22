# B132 相机运动补偿与跟踪修复（2026-12-23）

## 日志证据

输入：`nvwa_b132_debug_20261223_033030_301829.tar.gz`。

- 1662 条几何诊断记录；35 帧完整 RGB-D 原始样本。
- 2349 条有效实例记录全部使用 `OPTICAL_LOCAL`，没有一条使用 `ODOM`。
- 同一时段的 `track_odom_enabled=true`，但 `track_odom_tf_valid=false`。
- `PreviewGeometryKalman` 的有效实例诊断：`POSE_OUTLIER_HELD=523`、`NO_MATCH=265`、`COHERENT_REACQUIRE=49`、`CONTINUED=610`、`AMBIGUOUS_MATCH=30`。
- 序列 201→202：连续可见的同类块，图像框中心横移约 30 px，测量中心变化约 0.107 m，旧跟踪 ID 从 18 变为 22。旧本地关联门限为 85 mm，原始框重叠也不足以稳定关联。
- 日志中的 `flow_mode=false` / `flow_state=OFF` 来自 GUI 辅助跟踪模式；它不是几何节点的运动补偿状态。实际几何关联没有使用该光流结果。

## 根因

1. 主节点默认启用 `preview_track_use_odom`，但 TF Buffer/Listener 之前只在 `depth_preview=true` 时创建。正常 B54 双模式配置没有打开 depth preview，因此主节点没有 TF 监听器，导致一直退化到光学局部坐标。
2. `WeightedMaterialTracker` 在无 odom 时按相机坐标中的 3D 中心做 85 mm 门限；相机平移时静态目标在相机坐标中的中心也会移动，导致旧 ID 被丢弃。
3. 几何显示 Kalman 原来直接滤波相机坐标中的 CAD。相机运动时，历史状态和当前状态不在同一个参考系，造成拒绝/重捕获。
4. 当 odom TF 可用时，旧逻辑仍把显示滤波和重力假设留在 optical frame，没有充分利用 TF 的旋转。

## 修改

- TF Buffer/Listener 在启用 odom tracking、IMU gravity、显式 gravity frame 或 depth preview 时创建，不再依赖 GUI 深度预览开关。
- 有效 odom 时：
  - 物料关联继续使用 acquisition-time odom 中心；
  - CAD 显示 Kalman 在 odom 坐标中更新，渲染前把估计变换回当前 optical frame；
  - 当未显式配置其他重力源且启用了 level assumption 时，将 REP-103 odom 的 +Z 转换到当前 optical frame，避免相机滚转/俯仰被误判成塔倾斜。
- 没有 odom 时，使用上一帧真实灰度图对每个近期、当前可见的 track 做局部 LK 仿射跟踪，给关联器提供预测框。
  - 预测只用于身份关联，不作为新检测、分割、CAD、深度或操作证据。
  - 仍要求同类/尺寸兼容、深度连续、尺度变化受限和双向唯一匹配；流估计失败就不提供预测。
  - 只把真实当前帧保存为下一帧参考，不递归传播预测框。
- 放宽小目标局部 LK 的位移门限，并增加小 ROI 的角点支持；保留 RANSAC、前后向一致性和残差检查。
- 新增诊断：`track_motion_compensation`、`track_flow_hints`、`track_flow_attempted`、`track_flow_predictions`、`track_flow_used`、平均内点/残差、最大位移，以及逐实例 `track_association_source`。

## 安全边界与验证

- 光流只维持短期关联；不改变任何 CAD、尺寸、接触、独立证据、塔层认证或执行授权门限。
- 没有 odom 且光流不可靠时仍回退到原始 optical-local 关联，不强行分配 ID。
- 新增单元测试覆盖：相机运动超出旧 85 mm/原始框重叠门限时，只有可信 LK 预测才维持 track ID；小尺寸 ROI 在平移下可被跟踪。
- 需由 CI 完成 C++/OpenCV 与 ROS 2 编译，再由设备确认是否存在 `odom -> camera_color_optical_frame` acquisition-time TF。没有硬件实测前，不宣称相机运动场景已经完全解决。

## 设备复测重点

- `track_motion_compensation=ODOM_3D`：应当有有效 odom TF。
- `track_motion_compensation=LK_BOX_FLOW`：无 odom 时有可靠局部光流预测。
- `OPTICAL_LOCAL_NO_FLOW`：两种补偿均不可用，应继续调查相机纹理、曝光、帧间隔或 TF 发布。
- `track_association_source=LK_BOX_FLOW` 与 track ID 连续性应一起观察，不能只看卡片保持时间。
- `tower_gravity_source=ODOM_Z_UP` 仅在 odom 为 REP-103 重力对齐坐标系时成立。

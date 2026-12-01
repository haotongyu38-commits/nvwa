# B56：D455 重力参考与遮挡补全验收任务书

范围：仅 B56 R9 视觉诊断；不改变模型、跟踪关联判据、底盘、行为树、尺寸/接触/重投影阈值。补全不是独立 CAD 实测，不得计入 metric_full 或执行授权。

## 基线（e0ba6f02）
用户提供的最新压缩段只有 sequence 3644–4399，共 756 个独立 b54/trace/geometry 帧。完整录制器会轮转，不能把这个末段当成整场 4399 帧。
- RGB-D EXACT 756/756，末次 geometry_fps 29.9965。
- 当前 QUARTER_TURN 343，UNKNOWN 269，无整塔显示 144；语义 HELD 109。
- GUI 以 panel_task_sequence 去重 753 帧：当前确认 342，历史保持 109，待确认 300，结构确认方向待定 2。
- 竖直检查：52 帧、93 个候选拒绝；重力来源全为 OPTICAL_LEVEL_ASSUMPTION。
- 有补全输入 186 帧/195 个实例，70 帧尝试，8 帧成功，116 帧未尝试，其中 70 帧无整塔显示。
- 补全拒绝：AMBIGUOUS_TRANSLATION 28、NO_TWO_SIDE_PLANES 24、NON_ORTHOGONAL_PLANES 9、NO_SUPPORTED_CONTACT_EDGE 1。
- 8 帧成功的 raw tower ID 与 semantic display ID 不同，导致面板未显示补全参考。必须使用当前帧显式关联，不按数字相等猜测。
- NOT_STANDARD_CURRENT 148 帧；NOT_FULL_MEASURED 265 帧。拒绝原因可重叠，不可相加。

## 已实施
1. R9 三模型及 det-seg 的 B56 IPC 启动默认开启 D455 accel、gyro，驱动参数 unite_imu_method=2；订阅 /br/wrist/imu。legacy 保留既有配置。显式 B56_ENABLE_IMU=0 仅用于旧配置 A/B 诊断。
2. 重力估计：比力静态门 |norm(a)-9.81|<0.6，norm(w)<0.15；至少10样本且100ms，方向一致约3°，静态低通时间常数0.5s。有限陀螺传播最多300ms，IMU 样本年龄最多60ms，相邻样本间隔最多40ms。传播不是静态实测，单独标注。无有效参考则撤销重力相关证据，不用光学假设代替，不重置材质关联。
3. 使用采集时刻和真实 IMU header.frame_id 的 TF 旋转至图像光学坐标，不添加平移，不自造外参。IMU 模式优先于既有可选重力 TF；旧 A/B 模式保持原配置。静态门不能排除所有恒定线加速度，实机需验证。
4. 补全 ID 使用 semantic result.current_source_id 与当前输入绑定，且要求唯一非历史显示实例，无结构反证。输出仍为条件补全，不改变严格实测。
5. 补全入口诊断与执行使用同一判断式，并记录局部输入、可用塔链、匹配候选、预算及几何拒绝原因。不放宽条件补全几何限制。

## 测试
```bash
cd /data/workspace/nvwa_b56
git pull --ff-only origin b56-r9-three-models
bash scripts/b56.sh build
bash scripts/b56.sh test
bash scripts/b56.sh run three
```
另一个终端：
```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=21
ros2 topic info /br/wrist/imu -v
ros2 topic hz /br/wrist/imu
ros2 topic echo /br/wrist/imu --once --qos-reliability best_effort
ros2 param get /br/wrist unite_imu_method
```
从实际消息 header.frame_id 确认 TF，勿假定 frame 名称。
静止水平、静止倾斜约20度、左右转动、匀速推进、遮挡底层、无塔背景分别记录；不改变塔体真实方向。记录 IMU_MEASURED / IMU_GYRO_PROPAGATED / STALE 等来源、tilt、age、竖直拒绝、RGB-D同步、融合FPS、严格当前确认/历史/补全/UNKNOWN。有效 IMU 模式不得出现 OPTICAL_LEVEL_ASSUMPTION。相机倾角不随实际姿态变化则停止确认重力方向，检查 TF 和时间戳。
同轨迹 A/B 才能评价改善；目标保持约30Hz、EXACT+APPROX同步 >=99%，严格实测和方向正确性不退化。掉帧需分析 USB、调度与时间戳，不能直接归因带宽。不要先降低分辨率。
必要时开启 B56_COMPLETION_CLOUD_AUDIT=1，提供整场所有轮转段而非仅 latest.jsonl.gz，记录开销须单独评价。
后续：优先依据新重力参考下的失败分布及完整点云，研究独立侧面基准旋转和补全不确定性，不能为通过率降低几何门。

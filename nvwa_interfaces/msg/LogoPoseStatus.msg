# Pose 测量与双闭环状态（话题 /nuwa/vision/logo_pose_status）
#
# 为什么新开一个话题、而不是往 LogoOffset 里加字段
# ------------------------------------------------
# * LogoOffset 是"图像里 logo 在哪"的事实，字段语义已经稳定且被消费；
#   往里塞米制距离与各闭环状态会把两种粒度混进同一条消息里。
# * 本话题是**新增**的：旧话题、旧字段一个字节都没改 → 对现有消费方兼容影响为零。
# * 反过来，`LogoOffset.state` / `ServoVelocity.state` 的**取值语义**有一处收紧：
#   改动前 `range_aligned = !range_valid || |err|<=tol`，即距离未知时也报 3(ALIGNED)；
#   现在只有**联合完成**才报 3，距离未知报 5(HORIZONTAL_ONLY)。
#   用 `state >= 3` 判"完成"的消费方必须改成 `state == 3`。
#
# 未知量一律用 NaN，不用 0；三值语义见各 *_aligned / measurement_valid 字段。

std_msgs/Header header

# header.stamp = **原始采集时刻**（不是处理时刻、不是发布时间）
# header.frame_id = 位姿所在坐标系（"camera_head_link"）

string target_id

# 龄期（秒）= 收到时刻 - header.stamp。NaN = 时间基准不可用
float32 age_s
# 该测量当前是否仍可用于动作（龄期未超限且位姿有效）
bool fresh

# ---- 测量有效性 ----
bool measurement_valid
# 原因码；空串 = 有效。
# INSUFFICIENT_POINTS / DEGENERATE_COLLINEAR / LOW_COVERAGE / RANSAC_INLIERS_LOW /
# REPROJECTION_EXCEEDED / DEPTH_NEGATIVE / PLANAR_AMBIGUOUS / JUMP_EXCEEDED /
# INVALID_INTRINSICS / POSE_MODEL_MISMATCH / DETECTOR_MISMATCH / NO_POSE_DETECTION
string reason

# ---- 距离（米）----
# distance_m 的口径已固定：相机光心到**参考点**的直线距离（含横向分量），
# 不是沿光轴的 t_z，也不是车体系前向距离。
float32 distance_m
float32 target_distance_m
# distance_error_m = distance_m - target_distance_m；太远为正
float32 distance_error_m

# ---- 水平误差 ----
# 由**固定参考点**的投影得到，而不是随检测框变化的 bbox 中心。
float32 horizontal_px
# 视线角（弧度）。它是"目标相对相机视线的角度"，**不是车身偏航**。
float32 horizontal_angle_rad

# ---- 质量控制 ----
uint8 usable_keypoints
uint8 pnp_inliers
float32 reprojection_error_px
float32 coverage
float32 planarity
# IPPE 给出的候选解个数（>1 表示存在镜像解）
uint8 pnp_solutions

# ---- 闭环状态：分开表达，不合并 ----
bool horizontal_aligned
bool distance_aligned
bool joint_aligned
# 距离环是否真正在用。false 时 joint_aligned 恒为 false。
bool range_loop_active

# 与 LogoOffset.state / ServoVelocity.state 同值
uint8 state
uint8 STATE_IDLE=0
uint8 STATE_ACQUIRING=1
uint8 STATE_TRACKING=2
#! 联合完成（水平 + 距离都到位）
uint8 STATE_ALIGNED=3
uint8 STATE_LOST=4
#! 水平到位、距离未知或未到位
uint8 STATE_HORIZONTAL_ONLY=5

# 本帧主导原因码：ALIGNED / DISTANCE_UNKNOWN / DISTANCE_OFFSET /
# RANGE_LOOP_DISABLED / METRIC_NOT_READY / TRACKING / NO_MEASUREMENT
string alignment_reason

# ---- 位姿（camera_from_logo）----
# 仅当 measurement_valid 时有意义；轴约定 x 右 / y 下 / z 前（OpenCV 光学系）
float64 x_m
float64 y_m
float64 z_m
float64 yaw_rad

# ---- 后端 ----
# 0 NONE / 1 OPENCV_CPU / 2 ORT_CPU / 3 ORT_CUDA / 4 TENSORRT
uint8 backend
# "detect" 或 "pose"
string detector_type

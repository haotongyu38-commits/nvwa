# logo 在图像中的位置与对齐误差（**纯事实，不含任何控制量**）
#
# 用法：行为树/上位机拿它判断"TR 的 logo 是否已经对准相机中线"；
#       伺服节点拿它算速度。两者用同一份数据，避免"感知一份、控制一份"的漂移。
#
# 坐标系：像素坐标，原点在图像左上角，u 向右、v 向下（与 sensor_msgs/Image 一致）。
std_msgs/Header header

# 本帧是否有可信检测。false 时下面所有字段都无意义，消费方必须当作"没看见"。
bool valid

# 命中的类别名（训练时的类名，例如 "logo"）。空字符串 = 未分类。
string class_name

# bbox 四个角点，**顺序固定**：左上、右上、右下、左下（图像坐标系下的逆时针不可保证，
# 因为物体可能倒置；但顺序固定为 (min_u,min_v) (max_u,min_v) (max_u,max_v) (min_u,max_v)）。
# 用对角线交点算中心的目的：四个角点可各自独立校验（宽/高/对角线长度），
# 任何一个角点跳变都能被检测出来，而不是被"取平均"抹平。
geometry_msgs/Point[] corners

# 四角对角线交点（= bbox 中心，像素）
geometry_msgs/Point center

# bbox 尺寸（像素）
float32 width_px
float32 height_px

# 检测置信度（0–1）
float32 score

# ---- 与相机中线（主点）的偏差：这就是"像素差" ----
# dx_px = center.u - cx，向右为正；dy_px = center.v - cy，向下为正
float32 dx_px
float32 dy_px

# 像素差折算成视线角（弧度）：yaw_err_rad = atan(dx_px / fx)
# 用角度而不是像素做闭环的原因：像素误差同样 10 px，在 1 m 和 3 m 处代表的
# 转角差 3 倍，直接对像素做 PID 会在远处过冲、近处迟钝。
float32 yaw_err_rad
float32 pitch_err_rad

# 由 logo 已知实宽估算的距离（m）。width_px 太小时为 NaN（此时不要用它做距离闭环）。
float32 range_m

# 状态：0 IDLE / 1 ACQUIRING / 2 TRACKING / 3 ALIGNED / 4 LOST
uint8 state
uint8 STATE_IDLE=0
uint8 STATE_ACQUIRING=1
uint8 STATE_TRACKING=2
uint8 STATE_ALIGNED=3
uint8 STATE_LOST=4
#! 水平已对准，但距离未知或未到位 —— **不是**完成态（detector_type=pose 新增）。
#! 语义收紧说明：state=ALIGNED 现在只在**联合**对准（水平+距离）时出现；
#! 距离不可观测而只完成了转向时，报 5 而不是 3。
#! 用 `state >= 3` 判"完成"的消费方必须改成 `state == 3`。
uint8 STATE_HORIZONTAL_ONLY=5

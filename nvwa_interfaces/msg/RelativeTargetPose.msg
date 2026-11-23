# Logo 目标的相对位姿事实（M6，话题 /nuwa/vision/logo_relative_pose）
#
# **单一权威（P0-04）**：本话题与 /nuwa/vision/logo_pose_status 由同一个
# `LogoPoseFact` 派生（nvwa_tr_servo/logo_pose_fact.cpp），禁止各自再算一遍。
# 改造前本话题无条件走 bearing_only_pose()，导致 valid 恒 false、x_m/y_m 恒 NaN，
# 即使 PnP 成功 —— 消费方会看到两个话题互相矛盾的结论。
#
# 三档来源。**source_level 只是"资格"，不是"结论"**（R3.1.1 修正旧注释）：
#   valid=true  source_level=0  PnP 精测，x/y 是米制参考点 —— 高等级几何来源，
#                               但**不**等于允许精放
#   valid=true  source_level=1  倾角二义（PLANAR_AMBIGUOUS），平移可能可用、姿态未知
#   valid=false source_level=3  方位降级或丢失，x/y 为 NaN，仅原因码有意义
#
# 真正的运动授权必须另过 `allows_precise_placement()` + 误差预算 + TTL + 坐标系门控
# （见 nvwa_facts/contracts.hpp 与 nvwa_br_mission_runner/placement_gate.hpp）。
# 把"L0"直接当成"可以放"是本项目已经踩过的坑。
#
# **禁止用 bbox 四角硬做 PnP**（bbox 是轴对齐矩形，不是真实投影角点）。

std_msgs/Header header

string target_id

# 相对位姿。**轴语义由 header.frame_id 决定，二者必须同源（审查项 3）**：
#   frame_id = camera_optical_frame（solvePnP 原生）: x 右 / y 下 / z 前
#   frame_id = base_link（仅在声明相机安装标定后）  : x 前 / y 左 / z 上
# 改造前 servo 直接填 tvec（光轴系）却把 frame_id 写成 camera_head_link，
# 等于"右"被当成"前"、"下"被当成"左"，标签也在撒谎。
# 未声明安装标定（camera_mount.declared=false，当前仓库默认）时，
# 只会出现 camera_optical_frame：要车前向/横向必须先做光轴系->车体系的转换。
float64 x_m                             # 见上（frame 决定轴）；方位降级时为 NaN
float64 y_m                             # 见上（frame 决定轴）；方位降级时为 NaN
float64 z_m                             # 见上（frame 决定轴）；方位降级时为 NaN
float64 yaw_rad                         # 绕 frame_id 的 z 轴朝向；无定义/降级时为 NaN（见下）

# 目标姿态矩阵（行主序 3x3，列 0 = 目标 x 轴），语义随 header.frame_id。
#
# 为什么需要它：`yaw_rad` 只能表达"绕 z 轴的朝向"。车体系下正对镜头的竖立 Logo
# 其 x 轴近似竖直，这个角**本来就没有定义** —— 此时 yaw_rad 如实给 NaN，
# 完整姿态由本矩阵承载。改造前 servo 把 PnP 的光轴系 yaw 原样透传却配上
# base_link 之类的标签，等于姿态和位置不在同一个坐标系里。
# 只有在 rotation_valid=true 时才有意义。不可观测时九个元素**全是 NaN**。
# 改造前这里是默认单位矩阵，倾角二义时会被原样发出去 —— 等于凭空造了一个
# "目标正对着我"的姿态。默认值不是测量值，不许冒充。
float64[9] rotation_target
bool rotation_valid                     # rotation_target 是否为真实测量

# 协方差对角线 (x, y, yaw)，米²/弧度²；方位降级时为 NaN
float64[3] covariance

# 重投影误差（像素）；非 PnP（方位降级）时为 NaN
float32 reprojection_error_px

# true = **参考点平移可用**（PnP 成功且重投影误差达标）。
# 注意：valid=true 不代表姿态可用 —— 倾角二义时 valid 仍为 true 而 rotation_valid=false。
bool valid
uint8 source_level                      # 0=精测可精放；1=可抓取不可精放；3=方位降级
string reason                           # 空串=有效且无保留；否则必为具体原因码

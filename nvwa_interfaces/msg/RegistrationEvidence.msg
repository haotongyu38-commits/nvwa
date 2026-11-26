# 一次配准尝试的**真实**质量证据。
#
# 这是 A53-01 的契约落地。没有它，"配准是否成功"在系统层面不可判定——
# map->odom 是否存在、是否为单位阵、更新周期多快，都无法区分
# "配准成功且恰在初始位姿" 与 "从未配准只回放 init_pose"。
#
# 硬约束：
#   * 不许用人工开关替代本消息；没有真实采样就必须保持 UNKNOWN。
#   * header.stamp 必须是**采集时间**（配准所用点云的时刻），不是发布时刻。
#   * pose_covariance 拿不到就填 NaN，**绝不填 0**（0 = 完美精度）。
#   * prior_map_id 必须能唯一标识先验地图版本，否则无法发现用错图。

std_msgs/Header header

# ---- 身份 ----
# 配准**尝试**序号，配准器每发起一次配准就递增 1，与成功与否无关。
#
# 为什么必须有：没有它，消费端无法区分"三次独立配准成功"和
# "同一条结果被发了三次"。后者会让连续可信帧数凭空累加，
# 于是重放一份旧证据就能骗过滞回。0 表示发布端没有提供。
#
# 注意 header.stamp 不能代替它：同一个配准结果可以被重发，
# 也可以带同一个采集时间；只有序号能唯一标识一次**尝试**。
uint64 registration_sequence

# ---- 结果 ----
bool converged                    # 优化是否正常收敛
uint16 iterations                 # 实际迭代次数
float32 fitness_score             # 配准残差（量纲由配准器定义，需在文档注明）
float32 processing_time_ms        # 本次配准计算耗时（GICP 内部，外部算不出来）

# ---- 有效性 ----
uint32 correspondences            # 找到的对应点对数量
uint32 inliers                    # 通过距离阈值的对应点对数量
float32 inlier_ratio              # inliers / correspondences，分母为 0 时填 NaN
uint32 source_points              # 参与配准的源点云点数
uint32 target_points              # 参与配准的目标（先验）点数

# ---- 退化程度 ----
# 6x6 位姿协方差，行优先，**ROS 约定顺序**：(x, y, z, roll, pitch, yaw)，
# 单位 m^2 / rad^2。下标 = 行*6 + 列，例如 yaw 方差在下标 35。
#
# !! 轴序陷阱 !!
# small_gicp 的 RegistrationResult::H 是**信息矩阵**，它的切空间顺序是
# [rx, ry, rz, tx, ty, tz]（旋转在前），与本节的顺序**相反**。
# 直接把 H 当协方差填进来，会得到一个数值合理、但轴标错的矩阵——
# 不报错、不崩溃、诊断全绿，只是判断的是错的方向。
# 发布端必须先做：H 求逆 -> 按 [rx,ry,rz,tx,ty,tz] -> 重排成 [x,y,z,rx,ry,rz]。
# 正确的换算已经实现并测试过，**直接调用**，不要自己再推一遍：
#   nvwa::registration::covarianceFromInformation(H, residual_scale)
# 它会完成 H 求逆、轴序重排（行列都换）、以及换算后的完整合法性复检。
#
# 注意 residual_scale（每个点的残差标准差 σ，米）必须由配准器给出：
# H^-1 本身没有米制单位，不除以已知噪声尺度就不能当米制不确定度。
# 给不出 σ 就填全 NaN —— 不知道就是不知道，不要默认成 1。
#
# 退化成 NaN 表示未知；**不许用 0 表示未知**（0 = 完美精度，下游会直接放行）。
float64[36] pose_covariance

# ---- 先验图身份 ----
string prior_map_id               # 先验点云版本/校验和，用于发现"用错图"

# ---- 与 TF 的绑定 ----
# 本证据对应的那一条 map->odom 的源时间戳。消费端必须校验它与
# 实际使用的那条 TF 是同一帧，否则证据和位姿可能对不上。
builtin_interfaces/Time tf_source_stamp

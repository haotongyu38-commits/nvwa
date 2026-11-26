std_msgs/Header header
uint8 state

# ---- 最终全局位姿不确定度（结果）----
# 语义：map 系下机器人位姿有多准。
#
# 全局位姿 = map->odom ∘ odom->base，所以总数要由**两个分量**合成：
#   配准分量（GICP 测得 map->odom 有多准）
#   里程计分量（Point-LIO 自身漂移界）
# 两个都有界时才给数值；缺任何一个就是 NaN（UNKNOWN）。
# 拿一个未测量的量去凑总数，等于编造精度——下游会把数字当成测量结果。
float32 position_std_m
float32 yaw_std_rad

# ---- 分解（诊断 + 分任务判定）----
# 全局配准分量：由**已校验**的 GICP 协方差折算。只有配准证据成立时才有数值，
# 否则 NaN。它回答"这次配准本身有多确定"，不包含里程计漂移。
float32 registration_position_std_m
float32 registration_yaw_std_rad

# 局部里程计分量：Point-LIO 自身的漂移上界。当前未标定，恒为 NaN。
float32 odom_position_std_m
float32 odom_yaw_std_rad

# 上面两个分量都已知、因此 position_std_m 是可信总数 -> true。
# 为 false 时 position_std_m 必然是 NaN，且 reason 会说明缺哪一半。
bool uncertainty_complete

bool odom_valid
bool global_pose_valid
string reason

# 世界状态表的一条记录（话题 /nuwa/vision/world_state）
#
# 视觉的主产品是这张表而不是坐标串。四条硬规则：
# 1. 槽位在启动时全部预注册为 UNKNOWN（状态空间可穷举）；
# 2. TTL 到期  state 变 UNKNOWN、confidence 归零、**source_level 同时降到 L3_PRIOR**；
# 3. 观测时间更旧的记录不得覆盖新记录（防表在旧值/新值之间抖动）；
# 4. UNKNOWN ≠ FALSE：前者是"没看清"，后者是"看清了但不合格"。

std_msgs/Header header

# 槽组：transfer / tower / pedestal / robot_pose
string group
string slot_id

# 状态字符串（各组取值不同，见 docs/ros_interfaces.md）
string state

float32 confidence
float64 observed_at_s               # 观测时刻（不是写入时刻）
uint8 source_level
float64 ttl_s
string detail                       # 理由码 / 残差 / 算子名；过期时含 TTL_EXPIRED(was=…)

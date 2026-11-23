# 单层方块的三维棱线/位姿重建事实（M2，话题 /nuwa/vision/cuboids）
#
# 与 Block 的分工：Block 是"传递区散件"事实（品类/抓取位姿/翻转方案）；
# CuboidObservation 是"某一件已定位方块的几何重建"（棱线、位姿、协方差、可见面），
# 供层间对齐（LayerAlignment）与精对位消费。两者由 track_id 关联。
#
# 关键语义：valid=false 时下面几何字段都不可信，消费方必须当作"没看见"；
# pose_covariance 里无法估计的自由度用 NaN（不是 0，0 = 假装很准）。

std_msgs/Header header

string track_id                        # 时序跟踪 ID（与 Block.track_id 对齐）
string slot_id                         # 槽位 id（transfer_01… / l1_public_1…）

# 品类：0=UNKNOWN, 1=HEAVY_350（塔基/中段）, 2=TOP_200（塔顶）
uint8 kind

# 队伍颜色：0=UNKNOWN, 1=RED, 2=BLUE
uint8 team_color

# 方块几何中心（base_link 系，由顶面平面 + 已知高度反推，不是被遮挡点云的质心）
geometry_msgs/Pose pose

# 由 kind 推导的三边尺寸（350³ / 200³，非实测三边）
geometry_msgs/Vector3 dimensions

# 位姿协方差对角线 (x,y,z,roll,pitch,yaw)，米²/弧度²；不可估计自由度为 NaN
float64[6] pose_covariance

# 已恢复的三维棱线数量（observable 的条数，可能 < 12）
uint32 visible_edge_count

# 可见面的名字（"+Z"/"+X"/"-X"/"+Y"/"-Y"）
string[] visible_faces

float32 confidence
bool valid
string reason                          # valid=false 时的原因码

# 顶面轮廓实测边长（米）。与 dimensions（由 kind 推导的先验真值）分离：
# 两者之差就是"这条观测有多可信"的证据。被遮挡/串件时实测值会明显偏离先验。
float64 measured_edge_long_m
float64 measured_edge_short_m

# 顶面轮廓可见度 = 实测最小面积矩形面积 / 已知边长面积。被遮挡时 < 1。
# 低于 operators.cuboid.min_top_visible_ratio 时 fit_cuboid 直接返回 UNKNOWN。
float64 top_visible_ratio

# 中心估计用到的独立约束数（顶面轮廓 + 已关联 OBB 的棱线）。少于
# operators.cuboid.min_center_constraints 时中心不可观测。
int32 center_constraints

# 已恢复的三维棱线（含起点/终点/方向/所属方块/可观测性/与 OBB 理想棱线的偏差）。
# 这就是"用方块棱线判断是否对齐"的原始数据；上下层同 edge_index 的棱线即为对应棱线。
nvwa_interfaces/CuboidEdge3D[] edges_3d

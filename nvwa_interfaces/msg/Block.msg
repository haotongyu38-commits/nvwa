# 一件比赛用品的事实（terms 11/12/13）
#
# **只有两种品类**：350 mm（塔基或中段，术语 12 规定两者完全相同，视觉不区分层位）
# 和 200 mm（塔顶）。层位角色由行为树请求决定，视觉不猜。

std_msgs/Header header

# 槽位 id（transfer_01…）。与 SlotRecord 的 join 键
string slot_id

# 跨帧稳定轨迹 id（track_id）。与 slot_id 分开保存：前者管身份，后者管位置
string track_id

# 品类：0=UNKNOWN, 1=HEAVY_350（塔基/中段）, 2=TOP_200（塔顶）
uint8 kind

# 颜色：0=UNKNOWN, 1=RED, 2=BLUE
uint8 color

# 朝上的面：0=UNKNOWN, 1=PURE_RED, 2=PURE_BLUE, 3=MIXED（半红半蓝，不可直接封顶）
# 只有 PURE_* 能直接用于封顶（3.5.6：塔顶得分归顶面颜色）
uint8 up_face

# 来源等级：0=L0_ROI_3D（允许精放）, 1=L1_2D_DEPTH（粗抓）, 2=L2_SINGLE_3D, 3=L3_PRIOR（只够走近）
uint8 source_level

float32 confidence
bool graspable              # 等级达 L1 且置信度足够

# 叠放层号：0=最上层可直抓；>0=下面还压着几件（3.4.5 允许 TR 把件放在传递区地板）
uint8 stack_index

# base_link 下的**当帧相对位姿**（不是 map 坐标）
geometry_msgs/Pose pose

# 顶面中心（抓取/叠放用的接触点）
geometry_msgs/Pose top_pose

geometry_msgs/Vector3 dimensions

# 仅 200 件有意义；350 件里 needed=false 表示"不适用"
FlipPlan flip

# 该件在彩色图中的像素框 (xmin,ymin,xmax,ymax)，供调试窗口把标签叠在件上。
# image_bbox_valid=false 时这 4 个数无意义（几何降级路径没有 2D 连通域，只有 3D 点）。
# **追加字段**（只加不改）：既有字段的序号与语义保持不变。
int32[4] image_bbox
bool image_bbox_valid

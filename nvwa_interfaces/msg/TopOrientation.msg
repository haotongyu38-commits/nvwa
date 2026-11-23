# 塔顶混色方向事实（M4，话题 /nuwa/vision/top_orientation）
#
# 从可见混色面的红蓝空间方向推断纯红/纯蓝面 3D 法向与翻转方案。
# orientation_valid=false 时（拓扑未校验 / 镜像 / 180° 歧义 / 方向退化），
# 消费方**禁止据此翻转**；flip_plan_valid=false 表示无有效翻转轴/角。

std_msgs/Header header

string slot_id

# 当前朝上的面类型（术语 13：开赛时某一侧面向上 -> 3=MIXED）
uint8 up_face

# 混色面上红→蓝的空间方向（单位向量，水平面内）；方向不可测时为零向量
geometry_msgs/Vector3 mixed_face_red_direction_3d

# 推断的纯红面法向（水平，单位向量）
geometry_msgs/Vector3 red_pure_normal

# 推断的纯蓝面法向（= -red_pure_normal）
geometry_msgs/Vector3 blue_pure_normal

# 红蓝 3D 方向是否唯一确定（无歧义）
bool orientation_valid

# 是否已给出有效翻转轴/角
bool flip_plan_valid

# 翻转轴（单位向量、水平；无效时零向量）
geometry_msgs/Vector3 flip_axis

# 翻转角（度），默认 +90.0
float64 flip_angle_deg

float32 confidence
string reason                          # 空串=方向有效

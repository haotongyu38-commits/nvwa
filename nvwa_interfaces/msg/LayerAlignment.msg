# 上下两层方块的三维对齐事实（M3，话题 /nuwa/vision/layer_alignment）
#
# 比较的是上下两层拟合出的 3D 几何边与面（ObservedCuboid），不是被遮挡点云的质心。
# 中心偏移（dx/dy）与竖直度（tilt）是两个不同量，不能并成一个"对齐"开关。
# valid=false 时 reason 区分"没看清"（LOWER/UPPER_UNOBSERVABLE，应重测）
# 与"看清但不合格"（*_EXCEEDED / SUPPORT_INSUFFICIENT，应纠错）。

std_msgs/Header header

string tower_slot                        # 所属建塔处（l1_public_1…）
string lower_id                          # 下层 track_id
string upper_id                          # 上层 track_id

float64 dx_m                             # 上层相对下层的横向中心偏移 x（base_link）
float64 dy_m                             # 上层相对下层的横向中心偏移 y
float64 delta_yaw_rad                    # 相对偏航（按正方形 90° 对称归一）
float64 tilt_deg                         # 层面法向夹角 / 整塔竖直度（度）
float64 support_overlap_ratio            # 上层底面投影与下层顶面投影重叠面积占比 [0,1]
float64 max_extent_m                     # 上层底面投影相对塔位中心的最大水平包络（3.5.1）

bool valid
float32 confidence
string reason                            # 空串=对齐合格

# --- M9：对应棱线的逐边误差 ---
#
# 中心偏移（dx/dy）答不出"哪条边超了、往哪个方向修"；下面这些字段才是那个答案。
# 上下层同一个 edge_index（同一条 OBB 棱线）配成一对，逐对给出距离/夹角/端点差。

nvwa_interfaces/EdgePairError[] edge_pairs
int32 edge_match_count                   # 参与配对的可观测棱线对数
float64 edge_max_error_m                 # 全部对应棱线的最大距离误差（米）
float64 edge_angle_error_deg             # 全部对应棱线的最大夹角误差（度）

# 是否已用边线证据做出判定（配对对数 >= min_edge_matches）。
# false 表示"边线看不出来"：此时 valid=true 只代表中心/偏航/支撑合格，
# 消费方**不得**把它理解成"棱线也对齐了"。
bool edge_alignment_valid

# 边线证据与中心证据互相矛盾（边线全合格但中心超限，或反之）-> 按 UNKNOWN 处理。
bool edge_evidence_conflict

# 上层相对下层"应该往哪边修"的水平修正量（米，下层坐标系）。
# 正数表示上层偏在 +X/+Y 一侧。仅当 edge_alignment_valid=true 时有意义。
float64 correction_x_m
float64 correction_y_m

# 中心偏移的 1σ 合成不确定度（米）。NaN = 无法估计。
# **判定必须用它**：对 10 mm 门限，点估计 9.9 mm 且 σ=6 mm 时不能宣布"合格"，
# 应返回 reason=CENTER_UNCERTAIN（UNKNOWN）。
float64 center_uncertainty_m

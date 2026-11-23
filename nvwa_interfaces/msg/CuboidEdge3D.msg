# 一条三维棱线（M9，嵌在 CuboidObservation.edges_3d 里）
#
# 为什么必须带身份：只有"上下层同一条棱"才可比。没有 edge_index，层间对齐只能退化成
# 比较两个中心点，答不出"哪条边超了、往哪个方向修"。
#
# 坐标一律 base_link，单位米。observable=false 时 start/end 不可信，消费方必须忽略。

geometry_msgs/Point start
geometry_msgs/Point end
float64 length_m

bool observable                          # 两侧平面交线成功解出且关联上了 OBB
float32 confidence                       # 0–1，由两侧平面拟合残差归一

# 棱线身份：OBB 棱线索引 0–11（0–3 顶面棱、4–7 底面棱、8–11 竖直棱）；-1 = 未关联
int32 edge_index
string cuboid_id                         # 所属方块 id（track_id / slot_id）
int32 direction_axis                     # 0=X 向, 1=Y 向, 2=竖直, -1=未定
int32 side_sign                          # 水平棱：沿另一水平轴的 +1/-1；竖直棱：0
float64 obb_residual_m                   # 端点/中点与所属 OBB 理想棱线的偏差（米）
string reason                            # 不可观测/未关联时的原因码

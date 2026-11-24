# 一对**对应棱线**的对齐误差（M9，嵌在 LayerAlignment.edge_pairs 里）
#
# 这就是"这一层相对下一层，X 偏了多少毫米、棱线夹角多少、该往哪边修"的逐边答案。

int32 lower_edge_index                   # 下层侧 OBB 棱线索引（0–11）
int32 upper_edge_index                   # 上层侧 OBB 棱线索引（0–11）
int32 direction_axis                     # 0=X 向, 1=Y 向, 2=竖直

float64 distance_m                       # 两条棱线的垂直距离（水平棱=平行线间距，竖直棱=水平间距）
float64 angle_deg                        # 方向夹角（归到 [0,90]，方向正负不影响是否平行）
float64 offset_x_m                       # 上层中点相对下层的带符号偏移（下层系）
float64 offset_y_m
float64 endpoint_gap_m                   # 两条棱线长度之差（只作诊断：遮挡会导致非零）
bool observable                          # 两条棱线都可观测且已关联到 OBB

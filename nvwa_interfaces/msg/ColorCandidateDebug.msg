# 单个颜色候选的调试信息（话题 /nuwa/vision/debug/candidates 的数组元素）。
#
# 只读调试流：与生产 observe_transfer 的 ColorComponent 一一对应，**不写世界状态、
# 不触发任务事件**。GUI 据此在对应采集帧上叠加，stamp 不符时标 STALE_OVERLAY。

int32 candidate_id        # 本帧内唯一（0 起）
string camera_id          # head / wrist
string request_id         # zone / request_id（无请求时为空 = Debug Preview）

# 颜色：0=UNKNOWN, 1=RED, 2=BLUE
uint8 color

# 闭区间 bbox [x0,y0,x1,y1]，整幅图坐标
int32[4] bbox
int32 pixel_count
float64 fill_ratio

# ROI 深度统计（T5 拆分 NO_ROI_DEPTH 后输出）：有效深度比例与样本数，
# 用于判断"是没同步/没深度，还是 ROI 里压根没有效深度"。
float64 depth_valid_ratio
int32 depth_point_count

# 阶段：COLOR_CANDIDATE（仅颜色连通域）/ ROI_DEPTH_FAIL / TF_FAIL /
#       ACCEPTED（算子接受）/ REJECTED（算子拒绝）
string stage
# 早退/拒绝原因码（NO_ROI_DEPTH / NO_TF / 算子 reason…）；ACCEPTED 时为空
string reason

# ---- 局部 RGB-D 实例分割 + 几何证据（T3/T6a 整改）----
# 颜色连通域**不等于**物体：背景横幅、桌面、屏幕都能连通成一大片。
# 下面这些字段把"几何上到底验证到了什么"带出来，
# 让 GUI 与日志能区分 COLOR_ONLY / GEOMETRY_VALIDATED / FACT_CONFIRMED 三层。
#
# 分割状态：OK / MULTIPLE_DEPTH_LAYERS / DEPTH_DISCONTINUITY / NO_SEED / NO_INSTANCE
string segment_status
# 该候选切出的**可用**三维实例数（0 = 只有颜色，没有任何几何支持）
int32 instance_count
# 几何证据状态：OK / SINGLE_FACE_ONLY / NO_PLANE / DEGENERATE / INSUFFICIENT_DEPTH
string geometry_status
# 实测边长（米；未测到为 NaN 语义的 0 且 measured_valid=false）
float64 measured_long_m
float64 measured_short_m
bool measured_valid
# 尺寸证据等级：NONE / PARTIAL / MEASURED / INFERRED —— 实测与推断不许混用
string size_evidence

# ---- 多实例唯一身份（P0-4）----
# 一个颜色连通域会被深度连续性切成多个三维实例，每个实例必须有自己的身份，
# 否则 GUI 与生产诊断回填会"张冠李戴"：下标错位会把拒绝项标成 ACCEPTED。
#
# candidate_id 保持原语义：本帧颜色连通域下标（0 起），多个实例会共享同一个值。
# 下面三个字段把"颜色候选 / 三维实例 / 生产候选"三层身份显式分开：
int32 color_candidate_id      # 颜色候选下标（= candidate_id，语义显式化）
int32 instance_id             # 该颜色候选内第几个三维实例（-1 = 纯颜色候选，无实例）
int32 production_candidate_id # 本帧内唯一的生产候选编号（-1 = 未进入生产候选）
float64 capture_stamp         # 采集时刻（秒），用于同帧/同相机关联，杜绝串画
int32[4] instance_bbox        # 实例像素 bbox（纯颜色候选时为颜色候选 bbox）
bool mask_valid               # 是否有可信实例掩膜（无掩膜时 false）
uint8[] instance_mask         # bbox 相对二值掩膜（行优先，1=实例像素；宽高由 instance_bbox 推导）

# ---- 分割可解释性与 ROI 不变量（W1-R7.1）----
# expanded_roi_bbox 是真正传给深度区域生长的搜索窗（闭区间），不能用颜色 bbox 代替。
int32[4] expanded_roi_bbox
uint64 color_mask_pixels       # ROI 内原始颜色 mask 像素（含无效深度）
uint64 valid_seed_pixels       # 颜色命中且深度有效，实际成为生长种子的像素
uint64 grown_pixels            # 区域生长真实访问的有效深度像素（达到存储上限后仍继续计数）
uint64 stored_points           # 实际保留用于几何的点数
uint64 outside_color_pixels    # 当前实例内、不在该颜色 mask 中的生长像素
float64 growth_ratio           # grown_pixels / max(valid_seed_pixels, 1)
float64 outside_color_ratio    # outside_color_pixels / max(grown_pixels, 1)
float64 depth_min_m
float64 depth_max_m
float64 depth_span_m
float64 extent_m
string segment_state           # SEGMENTED / BACKGROUND_CONNECTED / INSTANCE_OUTSIDE_ROI / ...
string segment_reason
bool instance_inside_roi       # instance_bbox 完全位于 expanded_roi_bbox 内

# 只有正式事实发布后才填写；候选编号和 production_candidate_id 都不是跨帧身份。
string track_id                 # 真实跨帧 Track ID；未确认事实时为空
uint8 confirmed_kind            # 0 UNKNOWN / 1 HEAVY_350 / 2 TOP_200

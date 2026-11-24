# 单阶段诊断（话题 /nuwa/vision/debug/diagnostics 的数组元素）。
#
# 描述生产链某一步的通过/拒绝/跳过原因，让"UNKNOWN 为什么 UNKNOWN"可解释（T5 也用它）。

# 阶段名：INPUT / SYNC / COLOR / ROI_DEPTH / TF / GEOMETRY / SEMANTIC / TRACK / FACT
string stage

# OK（通过）/ SKIP（未到达该步）/ FAIL（该步拒绝/早退）
string status

# 原因码：NO_IMAGE / NO_COLOR_COMPONENT / NO_ROI_DEPTH / NO_TF /
#        GEOMETRY_UNOBSERVABLE / SEMANTIC_REJECTED / ...（空 = 无原因）
string reason

# 关联候选 id；-1 = 无关联（帧级/请求级阶段）
int32 candidate_id

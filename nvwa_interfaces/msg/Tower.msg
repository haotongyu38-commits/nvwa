# 一个建塔处的事实（术语 19 / 3.5.1 / 3.5.2 / 8.1.6b）
#
# 判据只看"总高 + 顶层宽"：塔基与中段同宽同高（术语 12），外轮廓数不出层数；
# 上层又会把下层的顶面挡住。所以 0.35/0.70/0.90 三档 + 顶层宽 0.35/0.20 才能定状态。

std_msgs/Header header
string slot_id
string level                        # "L1" / "L2"
bool is_public_build_zone           # 3.6.1 的"公共建塔处"判据

# 状态：0=UNKNOWN, 1=EMPTY, 2=FOUNDATION_PLACED, 3=STACK_READY,
# 4=COMPLETE, 5=WRONG_ORDER（8.1.6b 不得分）, 6=OCCUPIED_OR_INVALID,
# 7=LEANING（三层齐全但倾斜超判据：继续叠层会倒）
uint8 state

float32 height_m                    # **实测总高**，不是 Δz 之和
float32 top_edge_m                  # 顶层水平长边：0.20=塔顶在最上；0.35=顶层是 350 件
float32 footprint_m                 # 水平包络（3.5.1：不得超出 500 mm 建塔处）

float64 verticality_deg             # 塔轴与重力夹角
bool verticality_valid              # 层数<2 时为 false（测不出 ≠ 很直）

# 顶层顶面类型：取值同 Block.up_face；3.5.6 的归属由它决定
uint8 top_face

# 该塔的得分归属：0=UNKNOWN, 1=RED, 2=BLUE（由 top_face 推出）
uint8 scoring_team

string[] layers                     # 例如 ["BOX","BOX","TOP"]
float32 confidence
uint8 source_level

# ---- 结构完整与几何合格分离（追加字段，禁止重排上面既有字段） ----
# 三层齐全、层序正确（由总高+顶层宽推出），不含对齐/垂直度结论
bool structurally_complete

# 是否观测到有效垂直度/错位证据并据此判定"几何合格"：
# true=垂直度有效且在容差内、层间偏移在容差内；false=无有效证据或超限
bool alignment_verified

# alignment_verified=false 时的原因码（VERTICALITY_UNOBSERVABLE /
# LAYER_OFFSET_EXCEEDED / VERTICALITY_EXCEEDED）；空串=未涉及对齐判定
string alignment_reason

# ---- 敌我塔：逐层颜色与得分归属分离（追加字段，M5） ----
# 塔基层面的队伍颜色：0=UNKNOWN, 1=RED, 2=BLUE。只说明塔基颜色，不代表得分归属
uint8 foundation_team

# 中段层的队伍颜色：0=UNKNOWN, 1=RED, 2=BLUE。同理不代表得分归属
uint8 middle_team

# 塔顶朝上纯色面的队伍颜色：0=UNKNOWN, 1=RED, 2=BLUE（仅 top_face 纯色时非 UNKNOWN）
uint8 top_face_team

# ---- S0：整塔层间对齐的聚合结果（追加字段，禁止重排上面既有字段） ----
# 三层塔应有 2 对相邻层（0→1、1→2），二层塔 1 对，单层塔 0 对
int32 alignment_pair_count

# 其中"证据齐全且合格"的层对数
int32 alignment_pair_verified

# alignment_verified 是否来自**精确层间对齐**（棱线/中心），而不是 SlotOperator 的
# 点云切片粗判。false 时 alignment_verified 只代表"粗判层面看着合格"，
# 消费方不得把它当成"棱线已验证"。
bool alignment_precise

# 本轮是否要求棱线证据。用于区分两种完全不同的失败：
#   true + alignment_verified=false + reason=EDGE_EVIDENCE_MISSING -> 换角度重测
#   true + alignment_verified=false + reason=EDGE_DISTANCE_EXCEEDED -> 该纠错
bool alignment_requires_edges

# 一条视觉事件（话题 /nuwa/vision/events）
#
# 事件是**边沿触发**的：同一状态变化只发一次，不会每帧重复。
# 事件码只允许是事实（"塔已三层完整"），不允许出现意图（PICK/PLACE 之类）。

std_msgs/Header header

# 事件码，取值见 docs/ros_interfaces.md：
# LAYER_OK / TOWER_OK / TOWER_WRONG_ORDER / SLOT_OCCUPIED /
# TOP_NEEDS_FLIP / TOP_FACE_MISMATCH / NO_PIECE_IN_TRANSFER /
# NO_TOP_AVAILABLE / LOW_CONFIDENCE / PREDICTION_MISMATCH / STONE_SEATED
string code

string source_id                    # 触发事件的槽位/件
float32 confidence
string detail                       # 判定依据（含规则条号，便于赛后复盘）
float64 stamp_s

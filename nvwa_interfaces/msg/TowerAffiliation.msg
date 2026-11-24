# 一座塔的队伍归属事实（M5，话题 /nuwa/vision/tower_affiliation）
#
# foundation_team / middle_team 只是塔基/中段各自的颜色事实，不代表得分；
# scoring_team 必须由已确认的合法顶面（纯色朝上）决定，不能用塔基颜色代替；
# 混色顶面 / 顶面被遮挡时 scoring_team=UNKNOWN。

std_msgs/Header header

string slot_id

uint8 foundation_team                   # 0=UNKNOWN, 1=RED, 2=BLUE
uint8 middle_team
uint8 top_face_team
uint8 scoring_team

bool is_opponent_base                   # 塔基是否对手色（事实，非得分）
bool is_opponent_scoring                # 当前得分归属是否对手

bool valid                              # 是否可直接判定归属（结构完整 + 顶面纯色可见）
float32 confidence
string reason                           # 空串=有效；否则为原因码

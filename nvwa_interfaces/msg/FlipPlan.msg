# 塔顶翻转方案（术语 13 + 4.1.4 + 3.5.8）
#
# 背景：塔顶 4 个侧面半红半蓝、2 个顶面一红一蓝（互为对面）；裁判摆放时"某一侧面向上"。
# 因此要得到纯色顶面必须翻转 90°；两个纯色面互为对面，所以任意一件都能翻成任一种颜色，
# 不存在"挑一件红面朝上的"这种策略。视觉的任务就是给出这个旋转。
#
# 数学（符号极易写错）：纯色面法向 n 水平，绕单位轴 k 转 θ 时
# v_rot = n·cosθ + (k×n)·sinθ （因 n·k = 0）
# k = n × Z  k×n = +Z  转 +90° 后 n 落在 +Z
# k = Z × n  k×n = −Z  转 +90° 后 n 落到地下
# 实现会同时试两个轴并用 Rodrigues 回代验证，取真正能把 n 转到 +Z 的那个。

bool needed                  # 是否需要翻转：当前朝上已是纯色时为 false；
                             # 朝上半红半蓝（up_face=3）但本帧看不到纯色侧面时也报 false，
                             # 此时 axis 为零向量，“需要翻转但轴向未知”，消费方必须结合 up_face 判断

# 目标颜色：0=UNKNOWN, 1=RED, 2=BLUE
uint8 target_color

# 旋转轴，单位向量、**水平**（base_link 系）
geometry_msgs/Vector3 axis

# 旋转角（度），默认 +90.0；绕 axis 逆时针
float64 angle_deg

# ---- 三值语义（追加字段，禁止重排上面既有字段） ----
# 当前朝上的面是否需要翻转才能封顶：true=半红半蓝必须翻 / false=已纯色无需翻
bool flip_required

# 是否已给出有效且经 Rodrigues 回代验证的翻转轴/角：
# false 且 flip_required=true 表示"要翻但方向未知"——绝不执行，先重测/换视角
bool flip_plan_valid

# 本帧是否观测到足够判断纯色面 3D 朝向的信息（可见纯色侧面 + 有效颜色统计）
bool orientation_observable

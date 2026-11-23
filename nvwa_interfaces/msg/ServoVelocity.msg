# 伺服速度指令（**控制量**，只有本包与底盘驱动关心）
#
# 与 LogoOffset 分开的两个话题是有意的：
#   * LogoOffset 是事实，任何消费者都可以订阅（行为树判断"要不要对齐"）；
#   * ServoVelocity 是指令，带超时语义，超时未更新就必须停车（见 engaged）。
std_msgs/Header header

# 状态（与 LogoOffset.state 同值）：0 IDLE / 1 ACQUIRING / 2 TRACKING / 3 ALIGNED / 4 LOST
uint8 state

# true 时下面的速度是有效控制量；false 时消费方应把速度当成 0（例如丢目标、模型没加载、
# 图像过期）。**速度字段本身不做"清零"**，保留最后一帧值便于日志复盘。
bool engaged

# 底盘速度指令（base_link 系）
#   vx_mps ：前进为正（靠近目标）
#   vy_mps ：平移为正（当前策略固定为 0，留字段给后续横移对位）
#   wz_radps：逆时针为正（yaw 闭环输出）
float32 vx_mps
float32 vy_mps
float32 wz_radps

# 闭环输入回显（便于"为什么给了这个速度"一眼对账）
float32 dx_px
float32 dy_px
float32 yaw_err_rad
float32 range_m

# 与串口帧里的 seq 一致：上位机日志与下位机日志可以用它逐帧对齐
uint32 seq

# 状态常量（与 LogoOffset 同值）。3=ALIGNED 现在只在**联合**对准时出现；
# 只完成转向时是 5=HORIZONTAL_ONLY。用 `state >= 3` 判完成的消费方必须改成 `== 3`。
uint8 STATE_IDLE=0
uint8 STATE_ACQUIRING=1
uint8 STATE_TRACKING=2
uint8 STATE_ALIGNED=3
uint8 STATE_LOST=4
uint8 STATE_HORIZONTAL_ONLY=5

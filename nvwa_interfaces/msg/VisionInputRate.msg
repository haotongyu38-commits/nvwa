# 相机输入实况（话题 /nuwa/vision/debug/input_rate，1 Hz）。
#
# 为什么需要单独一个话题
# ---------------------
# `ros2 topic hz` 只能证明"话题上有数据在流"，**不能**证明视觉节点自己收到了多少帧。
# 两者之间的差（DDS 默认配置下大帧被丢、QoS 不匹配、回调被慢处理堵住）恰恰是
# "相机有画面、视觉没结果"的头号原因。所以这里报的是**节点侧回调**换算出的频率，
# 不是相机侧帧率；两者要分开看才有诊断价值。
#
# 证据等级：本话题只做观测，不改变任何判据。

std_msgs/Header header

# 节点实际收到的回调频率（1 s 滑动窗口）。
float64 rgb_hz
float64 depth_hz
float64 info_hz
float64 points_hz

# 最近一帧的采集龄期 = now - header.stamp（秒）；-1 = 还没有帧。
float64 rgb_age_s
float64 depth_age_s

# 最近一次成功配对的 RGB/深度时间差（毫秒）；-1 = 尚未配对。
float64 sync_delta_ms

# 最近 1 s 内：60 ms 同步门内配对成功次数 / 有图但配对失败次数。
uint32 sync_ok
uint32 sync_fail

# W1-R7.2：自节点启动以来的累计统计（不是 1 秒滑窗）。
# 必须满足 rgb_total = ok_total + fail_total + pending。
uint64 sync_rgb_total
uint64 sync_ok_total
uint64 sync_fail_total
uint64 sync_timeout_total
uint64 sync_overflow_total
uint64 sync_invalid_total
uint32 sync_pending

# 人读摘要，便于 ros2 topic echo 一眼定位（例：
# "rgb=29.8Hz depth=29.9Hz 帧龄rgb=41ms 深度=43ms 同步=2.1ms OK"）。
string summary

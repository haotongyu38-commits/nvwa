# 一帧的颜色候选调试数组（话题 /nuwa/vision/debug/candidates）。
#
# header.stamp 是**采集时刻**（不是处理时刻），frame_id 是相机光学系；
# GUI 必须按 stamp 与当前图像配对，失配显示 STALE_OVERLAY，绝不拿旧候选贴新图。

std_msgs/Header header
string request_id
nvwa_interfaces/ColorCandidateDebug[] items

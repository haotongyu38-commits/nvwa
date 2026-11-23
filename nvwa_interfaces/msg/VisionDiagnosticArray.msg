# 一帧的阶段性诊断数组（话题 /nuwa/vision/debug/diagnostics）。
#
# header.stamp = 采集时刻；request_id = zone / request_id（空 = Debug Preview）。
# items 按管线顺序 INPUT→…→FACT 排列；只读、不写世界状态、不触发任务事件。

std_msgs/Header header
string request_id
nvwa_interfaces/VisionDiagnostic[] items

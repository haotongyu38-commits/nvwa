// 把视觉伺服的"请求"接进唯一的速度出口。
//
// 结构
// ----
//   nvwa_tr_servo ──ServoVelocity（请求）──> 本节点 ──VelocityRequest──> VelocityArbiter
//                                          └── 20 Hz ──> cmd_vel（唯一出口）
//
// 三条不许破的规则（对齐工作书 §4）：
//   1. 视觉侧只发请求，本节点是**唯一**把请求变成 cmd_vel 的地方；
//   2. 急停优先级最高，且急停时输出零速、engaged=false（不沿用上一条速度）；
//   3. 请求过期（默认 500 ms 没有新消息）等价于源失联，仲裁器自然地回落到更低优先级。
#pragma once

#include <string>

#include "nvwa_interfaces/msg/servo_velocity.hpp"
#include "nvwa_velocity_arbiter/velocity_arbiter.hpp"

namespace nvwa::navigation
{
/// 纯函数：消息 -> 仲裁请求。放在头文件里是为了能被单测覆盖，不必起 ROS。
AlignCommand to_align_command(const nvwa_interfaces::msg::ServoVelocity & message, double fallback_stamp_s);
}  // namespace nvwa::navigation

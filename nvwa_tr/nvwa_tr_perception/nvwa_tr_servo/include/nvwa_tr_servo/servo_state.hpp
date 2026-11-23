// 伺服状态码：唯一定义处（`LogoOffset.msg` / `ServoVelocity.msg` / `LogoPoseStatus.msg`
// 里的 uint8 常量必须与本枚举同值）。
//
// 为什么从 servo_node.cpp 的匿名 namespace 里搬出来
// -------------------------------------------------
// 对准控制器（`alignment_controller`）是**纯计算**模块，要能脱离 rclcpp 单测。
// 状态码是它的输出之一，留在 .cpp 的匿名 namespace 里就只能靠复制粘贴维护，
// 而"两个地方各写一份状态码"正是这类状态机最容易出的错。
#pragma once

#include <cstdint>

namespace nvwa::servo
{
enum class ServoState : uint8_t
{
  kIdle = 0,
  kAcquiring = 1,
  kTracking = 2,
  kAligned = 3,
  kLost = 4,
  kHorizontalOnly = 5,
};

const char * state_name(ServoState state);

bool state_is_complete(ServoState state);
}  // namespace nvwa::servo

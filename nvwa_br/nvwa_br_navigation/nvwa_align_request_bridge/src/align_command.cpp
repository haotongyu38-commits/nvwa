#include "nvwa_align_request_bridge/align_command.hpp"

#include <cmath>

namespace nvwa::navigation
{
AlignCommand to_align_command(
  const nvwa_interfaces::msg::ServoVelocity & message, double fallback_stamp_s)
{
  AlignCommand command;
  command.engaged = message.engaged;
  command.vx_mps = std::isfinite(message.vx_mps) ? static_cast<double>(message.vx_mps) : 0.0;
  command.vy_mps = std::isfinite(message.vy_mps) ? static_cast<double>(message.vy_mps) : 0.0;
  command.wz_radps = std::isfinite(message.wz_radps) ? static_cast<double>(message.wz_radps) : 0.0;
  command.yaw_err_rad = static_cast<double>(message.yaw_err_rad);
  command.range_m = static_cast<double>(message.range_m);

  // 时间戳优先用消息头（传感器/控制时刻），退化时才用节点时钟：
  // 用"收到时刻"冒充"控制器算出时刻"会把延迟藏起来，这是 R7 明确禁止的错误。
  const double header_stamp_s = static_cast<double>(message.header.stamp.sec) +
    static_cast<double>(message.header.stamp.nanosec) * 1e-9;
  command.stamp_s = header_stamp_s > 0.0 ? header_stamp_s : fallback_stamp_s;
  command.source = message.header.frame_id.empty() ? "align" : message.header.frame_id;
  return command;
}
}  // namespace nvwa::navigation

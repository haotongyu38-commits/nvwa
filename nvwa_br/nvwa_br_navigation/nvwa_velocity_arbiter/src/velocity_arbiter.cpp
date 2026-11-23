#include "nvwa_velocity_arbiter/velocity_arbiter.hpp"

namespace nvwa::navigation
{
namespace
{
const char * priority_name(VelocityPriority priority)
{
  switch (priority) {
    case VelocityPriority::kEstop:
      return "ESTOP";
    case VelocityPriority::kRemote:
      return "REMOTE";
    case VelocityPriority::kAlign:
      return "ALIGN";
    case VelocityPriority::kNav:
      return "NAV";
  }
  return "UNKNOWN";
}
}  // namespace

void VelocityArbiter::request(const VelocityRequest & request, double now_s)
{
  requests_[static_cast<int>(request.priority)] = request;
  (void)now_s;  // 过期在 resolve 里按 now 判，避免"覆盖时顺带清理"的隐式副作用。
}

void VelocityArbiter::set_estop(bool estop)
{
  estop_ = estop;
}

VelocityOutput VelocityArbiter::resolve(double now_s) const
{
  VelocityOutput output;
  if (estop_) {
    output.active_source = "ESTOP";
    return output;  // 零速、engaged=false
  }

  // 按优先级从高到低找第一条**未过期**的请求。过期请求视为源已失联。
  for (int priority = 0; priority <= static_cast<int>(VelocityPriority::kNav); ++priority) {
    const auto entry = requests_.find(priority);
    if (entry == requests_.end()) {
      continue;
    }
    const VelocityRequest & request = entry->second;
    const double age_s = now_s - request.stamp_s;
    if (age_s > request_timeout_s) {
      continue;  // 过期：失联，让给更低优先级
    }
    output.vx_mps = request.vx_mps;
    output.vy_mps = request.vy_mps;
    output.wz_radps = request.wz_radps;
    output.engaged = true;
    output.active_source = priority_name(request.priority);
    return output;
  }
  return output;  // 无有效请求：零速
}

VelocityRequest make_align_request(const AlignCommand & command)
{
  VelocityRequest request;
  request.priority = VelocityPriority::kAlign;
  request.source = command.source;
  request.stamp_s = command.stamp_s;
  request.yaw_err_rad = command.yaw_err_rad;
  request.range_m = command.range_m;
  request.vx_mps = command.engaged ? command.vx_mps : 0.0;
  request.vy_mps = command.engaged ? command.vy_mps : 0.0;
  request.wz_radps = command.engaged ? command.wz_radps : 0.0;
  return request;
}

}  // namespace nvwa::navigation

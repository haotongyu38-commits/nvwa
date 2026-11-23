#include "nvwa_br_detector/target_display_state.hpp"

namespace nvwa::detector
{
namespace target_display
{

const char * to_string(State state)
{
  switch (state)
  {
    case State::NO_TARGET: return "NO_TARGET";
    case State::FRESH_EXACT: return "FRESH_EXACT";
    case State::HOLD_2D: return "HOLD_2D";
    case State::HOLD_UNLOCATED: return "HOLD_UNLOCATED";
    case State::EXPIRED: return "EXPIRED";
  }
  return "NO_TARGET";
}

Decision decide(const Input & input)
{
  Decision decision;
  decision.target_age_s = input.target_age_s;

  // 没有任何可信观测：从未锁定过，或目标已被清除。
  if (!input.has_target || input.target_age_s < 0.0)
  {
    decision.state = State::NO_TARGET;
    return decision;
  }

  // 不兼容优先于年龄：换相机、换图像尺寸、换数据来源，历史目标立刻作废，
  // 宁可没有任何框，也不能把 A 相机/A 分辨率的历史框画到 B 上。
  if (!input.camera_compatible)
  {
    decision.state = State::EXPIRED;
    return decision;
  }

  const double hold = input.hold_max_s > 0.0 ? input.hold_max_s : 0.0;
  if (input.target_age_s > hold)
  {
    decision.state = State::EXPIRED;
    return decision;
  }

  // 严格同帧：这是唯一的"当前有效性"状态，也只有这里允许用当前深度算距离。
  if (input.exact_frame)
  {
    decision.state = State::FRESH_EXACT;
    decision.draw_bbox = true;
    decision.allow_current_3d = true;
    decision.size_is_historical = false;
    return decision;
  }

  // 保有：画历史二维位置，但必须虚线 + 标历史实测，不许用当前深度重算。
  if (input.location_trusted)
  {
    decision.state = State::HOLD_2D;
    decision.draw_bbox = true;
    decision.dashed = true;
    decision.size_is_historical = true;
    return decision;
  }

  // 保有但无法确认当前位置：只留状态文字，不画误导性的旧框。
  decision.state = State::HOLD_UNLOCATED;
  decision.size_is_historical = true;
  return decision;
}

}  // namespace target_display
}  // namespace nvwa::detector

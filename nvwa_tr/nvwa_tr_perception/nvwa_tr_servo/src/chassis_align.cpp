#include "nvwa_tr_servo/chassis_align.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::servo
{
namespace
{
double clamp(double value, double limit)
{
  return std::max(-limit, std::min(limit, value));
}
}  // namespace

const char * to_string(AlignPhase phase)
{
  switch (phase) {
    case AlignPhase::kIdle:
      return "IDLE";
    case AlignPhase::kRotate:
      return "ROTATE";
    case AlignPhase::kTranslate:
      return "TRANSLATE";
    case AlignPhase::kFine:
      return "FINE";
    case AlignPhase::kDone:
      return "DONE";
  }
  return "UNKNOWN";
}

ChassisAlignController::ChassisAlignController(const AlignConfig & config)
: config_(config)
{
}

void ChassisAlignController::reset()
{
  phase_ = AlignPhase::kIdle;
  start_s_ = 0.0;
}

AlignOutput ChassisAlignController::update(const AlignInput & input, double now_s)
{
  AlignOutput output;

  // ---- 安全优先：任何一条触发就零速，且不进阶段机 ----
  if (!input.target_valid) {
    output.phase = phase_;
    output.reason = "TARGET_LOST";
    reset();
    return output;
  }
  if (std::isfinite(input.obstacle_distance_m) &&
      input.obstacle_distance_m < config_.stop_distance_m)
  {
    output.phase = phase_;
    output.reason = "OBSTACLE_STOP";
    reset();
    return output;
  }

  // 首次进入对位时记录起始时刻。
  if (phase_ == AlignPhase::kIdle) {
    phase_ = AlignPhase::kRotate;
    start_s_ = now_s;
  }
  if (now_s - start_s_ > config_.timeout_s) {
    output.phase = phase_;
    output.reason = "TIMEOUT";
    reset();
    return output;
  }

  const double distance = std::hypot(input.dx_m, input.dy_m);
  const double abs_yaw = std::fabs(input.dyaw_rad);

  // ---- 阶段机 ----
  if (phase_ == AlignPhase::kRotate) {
    if (abs_yaw <= config_.rotate_deadband_rad) {
      phase_ = AlignPhase::kTranslate;
    }
  } else if (phase_ == AlignPhase::kTranslate) {
    if (distance <= config_.translate_deadband_m && abs_yaw <= config_.rotate_deadband_rad) {
      phase_ = AlignPhase::kFine;
    }
  } else if (phase_ == AlignPhase::kFine) {
    if (distance <= config_.fine_deadband_m && abs_yaw <= config_.rotate_deadband_rad) {
      phase_ = AlignPhase::kDone;
    }
  }

  // ---- 各阶段输出 ----
  switch (phase_) {
    case AlignPhase::kRotate: {
      // 粗旋转：只转，不前进（先把朝向对正，避免斜着撞）。
      const double wz = clamp(config_.yaw_gain * input.dyaw_rad, config_.max_wz_radps);
      output.wz_radps = -wz;  // 误差逆时针为正 -> 逆时针为负 wz（ROS 约定）
      break;
    }
    case AlignPhase::kTranslate: {
      // 平移接近：前进追 x，可选横向追 y，同时小幅纠偏航。
      output.vx_mps = clamp(config_.translate_gain * input.dx_m, config_.max_vx_mps);
      if (config_.supports_omni) {
        output.vy_mps = clamp(config_.translate_gain * input.dy_m, config_.max_vy_mps);
      }
      output.wz_radps = -clamp(config_.yaw_gain * input.dyaw_rad, config_.max_wz_radps);
      break;
    }
    case AlignPhase::kFine: {
      // 精调：慢速逼近，速度随剩余误差缩小（P 控制 + 硬限幅即可）。
      output.vx_mps = clamp(config_.translate_gain * input.dx_m, config_.max_vx_mps);
      if (config_.supports_omni) {
        output.vy_mps = clamp(config_.translate_gain * input.dy_m, config_.max_vy_mps);
      }
      output.wz_radps = -clamp(config_.yaw_gain * input.dyaw_rad, config_.max_wz_radps);
      break;
    }
    case AlignPhase::kDone:
      output.done = true;
      break;
    case AlignPhase::kIdle:
      break;
  }
  output.phase = phase_;
  return output;
}
}  // namespace nvwa::servo

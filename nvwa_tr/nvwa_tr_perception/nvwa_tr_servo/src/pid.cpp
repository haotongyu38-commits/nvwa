#include "nvwa_tr_servo/pid.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::servo
{
namespace
{
constexpr double kMinDt = 1e-4;
}  // namespace

Pid::Pid(const PidConfig & config)
: config_(config)
{
}

void Pid::set_config(const PidConfig & config)
{
  config_ = config;
  reset();
}

void Pid::reset()
{
  integral_ = 0.0;
  d_state_ = 0.0;
  d_term_ = 0.0;
  p_term_ = 0.0;
  last_error_ = 0.0;
  last_output_ = 0.0;
  has_last_error_ = false;
}

double Pid::clamp(double value, double limit) const
{
  if (limit <= 0.0) {
    return value;
  }
  return std::max(-limit, std::min(limit, value));
}

double Pid::update(double error, double dt)
{
  // 死区：把误差当成 0，并且**清掉积分**（保留会让死区边缘处缓慢蠕移）
  if (config_.deadband > 0.0 && std::fabs(error) <= config_.deadband) {
    error = 0.0;
    integral_ = 0.0;
  }

  p_term_ = config_.kp * error;

  const bool dt_ok = std::isfinite(dt) && dt >= kMinDt && dt <= config_.max_dt_s;
  if (!dt_ok) {
    // 丢帧/首帧：只出比例项，积分与微分状态原样保留（不拿错误 dt 去积分）
    d_term_ = 0.0;
    const double out_only_p = clamp(p_term_, config_.out_limit);
    last_output_ = out_only_p;
    last_error_ = error;
    has_last_error_ = true;
    return out_only_p;
  }

  // 微分项（标准形式 d_term = Kd * de/dt，再一阶低通）。
  // 符号必须与比例项同向：误差在收敛（de/dt 与 e 反号）时微分项与输出反号 -> 阻尼。
  // 若写成 -(de/dt) 就变成"正反馈"，实机表现为越接近目标越猛、最终来回振荡。
  double d_raw = 0.0;
  if (has_last_error_) {
    d_raw = (error - last_error_) / dt;
  }
  if (config_.d_filter_hz > 0.0) {
    const double tau = 1.0 / (2.0 * M_PI * config_.d_filter_hz);
    const double alpha = dt / (tau + dt);
    d_state_ += (d_raw - d_state_) * alpha;
  } else {
    d_state_ = d_raw;
  }
  d_term_ = config_.kd * d_state_;

  double out_unsat = p_term_ + integral_ + d_term_;
  const bool saturated =
    (config_.out_limit > 0.0) && (std::fabs(out_unsat) >= config_.out_limit);
  const bool pushes_further = (out_unsat > 0.0 && error > 0.0) || (out_unsat < 0.0 && error < 0.0);

  // 条件积分：饱和且还在往同方向推时不积分（否则超调后要等积分泄放）
  if (!(saturated && pushes_further)) {
    integral_ = clamp(integral_ + config_.ki * error * dt, config_.i_limit);
  }

  out_unsat = p_term_ + integral_ + d_term_;
  double output = clamp(out_unsat, config_.out_limit);

  // 斜率限制（按 dt 折算）
  if (config_.slew_limit_per_s > 0.0) {
    const double max_delta = config_.slew_limit_per_s * dt;
    const double delta = std::max(-max_delta, std::min(max_delta, output - last_output_));
    output = last_output_ + delta;
  }

  last_output_ = output;
  last_error_ = error;
  has_last_error_ = true;
  return output;
}
}  // namespace nvwa::servo

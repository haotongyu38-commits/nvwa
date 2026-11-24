#include "nvwa_tr_servo/alignment_controller.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::servo
{
namespace
{
constexpr double kDegToRad = M_PI / 180.0;
}  // namespace

AlignmentController::AlignmentController(const ServoConfig & config)
{
  apply_config(config);
  target_distance_m_ = config.target_range_m;
}

void AlignmentController::apply_config(const ServoConfig & config)
{
  // PID 的死区与限幅直接由"对齐判据"驱动：死区 = 判据门限，限幅 = 速度上限。
  // 分开配会在两处出现不一致的阈值，表现为"PID 说到了、判据说没到"。
  PidConfig yaw = config.pid_yaw;
  yaw.deadband = config.yaw_deadband_deg * kDegToRad;
  yaw.out_limit = config.max_wz_radps;
  yaw_pid_.set_config(yaw);

  PidConfig range = config.pid_range;
  range.deadband = config.range_tolerance_m;
  range.out_limit = config.max_vx_mps;
  range_pid_.set_config(range);
}

bool AlignmentController::set_target_distance(double target_m)
{
  if (!std::isfinite(target_m) || !(target_m > 0.0)) {
    return false;  // 拒绝：绝不把非法目标悄悄夹成合法值
  }
  if (std::fabs(target_m - target_distance_m_) > 1e-9) {
    target_distance_m_ = target_m;
    range_pid_.reset();  // 旧目标下的积分项在新目标里是纯扰动
    joint_streak_ = 0;
  }
  return true;
}

void AlignmentController::reset()
{
  yaw_pid_.reset();
  range_pid_.reset();
  joint_streak_ = 0;
  had_measurement_ = false;
}

bool AlignmentController::range_loop_active(const ServoConfig & config) const
{
  return config.enable_range_loop && config.logo_metric_ready;
}

AlignmentOutput AlignmentController::update(const AlignmentInput & input, const ServoConfig & config)
{
  AlignmentOutput output;

  // 换目标 → 复位。不复位的话，上一目标的积分项会带着方向冲一帧，目标跳变还会
  // 被当成一次巨大的测量跳变打出微分尖峰。
  if (!target_id_.empty() && input.target_id != target_id_) {
    reset();
    output.reset = true;
  }
  target_id_ = input.target_id;

  if (!input.measurement_valid) {
    if (had_measurement_) {
      reset();
      output.reset = true;
    }
    output.state = ServoState::kAcquiring;
    output.reason = "NO_MEASUREMENT";
    output.engaged = false;
    return output;
  }
  had_measurement_ = true;

  const double angle =
    config.invert_yaw ? -input.horizontal_angle_rad : input.horizontal_angle_rad;
  const double deadband = config.yaw_deadband_deg * kDegToRad;

  // 目标在右（angle>0）→ 需要右转 → ROS 的 +wz 是逆时针 → 取负
  double wz = -yaw_pid_.update(angle, input.dt_s);

  double vx = 0.0;
  bool distance_known = std::isfinite(input.distance_m);
  const bool range_active = distance_known && range_loop_active(config);
  bool distance_close = false;

  if (range_active) {
    const double distance_error = input.distance_m - target_distance_m_;
    vx = range_pid_.update(distance_error, input.dt_s);  // 太远 → 正 vx（前进）
    distance_close = std::fabs(distance_error) <= config.range_tolerance_m;

    // 大水平误差时抑制前进：车还横着的时候往前拱，只会让目标更快出画
    const double inhibit = config.inhibit_forward_angle_deg * kDegToRad;
    if (inhibit > 0.0 && std::fabs(angle) > inhibit) {
      vx = 0.0;
    }
    // 接近目标时限速：距离环在死区附近容易过冲，末端用低速度收
    if (config.approach_max_vx_mps > 0.0 &&
      std::fabs(distance_error) < config.approach_slowdown_m)
    {
      vx = std::max(-config.approach_max_vx_mps,
          std::min(config.approach_max_vx_mps, vx));
    }
  }

  output.horizontal_aligned = std::fabs(angle) <= deadband;
  // 距离未知 / 距离环关闭 → **一律不算对齐**
  output.distance_aligned = range_active && distance_close;

  const bool joint_now = output.horizontal_aligned && output.distance_aligned;
  joint_streak_ = joint_now ? joint_streak_ + 1 : 0;
  const int required = std::max(1, config.joint_confirm_frames);
  output.joint_aligned = joint_now && joint_streak_ >= required;

  if (output.joint_aligned) {
    // 完成态：明确不发力（与旧实现一致），由下位机超时兜底停车
    output.vx_mps = 0.0;
    output.wz_radps = 0.0;
    output.engaged = true;
    output.state = ServoState::kAligned;
    output.reason = "ALIGNED";
    return output;
  }

  output.engaged = true;
  output.vx_mps = vx;
  output.wz_radps = wz;

  if (output.horizontal_aligned) {
    // 水平到了、距离没到。这里**不是**完成态，必须能与 kAligned 区分开。
    output.state = ServoState::kHorizontalOnly;
    if (!distance_known) {
      output.reason = "DISTANCE_UNKNOWN";
    } else if (!range_loop_active(config)) {
      output.reason = config.enable_range_loop ? "METRIC_NOT_READY" : "RANGE_LOOP_DISABLED";
    } else {
      output.reason = "DISTANCE_OFFSET";
    }
    return output;
  }

  output.state = ServoState::kTracking;
  output.reason = "TRACKING";
  return output;
}
}  // namespace nvwa::servo

#include "nvwa_chassis_velocity_gate/chassis_velocity_gate.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::navigation
{

const char * localizationStateName(LocalizationState state)
{
  switch (state) {
    case LocalizationState::kUninitialized:
      return "UNINITIALIZED";
    case LocalizationState::kOdomOnly:
      return "ODOM_ONLY";
    case LocalizationState::kGlobalTracking:
      return "GLOBAL_TRACKING";
    case LocalizationState::kDegraded:
      return "DEGRADED";
    case LocalizationState::kLost:
      return "LOST";
  }
  return "UNKNOWN";
}

void ChassisVelocityGate::reset() { reset(GateParams{}); }

void ChassisVelocityGate::reset(const GateParams & params)
{
  params_ = params;
  estop_ = false;
  nav_canceled_ = false;
  cancel_stamp_s_ = 0.0;
  has_nav_ = false;
  nav_vx_ = nav_vy_ = nav_wz_ = 0.0;
  nav_stamp_s_ = 0.0;
  has_transformed_ = false;
  transformed_vx_ = transformed_vy_ = transformed_wz_ = 0.0;
  transformed_stamp_s_ = 0.0;
  has_localization_ = false;
  localization_state_ = LocalizationState::kUninitialized;
  localization_stamp_s_ = 0.0;
}

void ChassisVelocityGate::onNavCommand(double vx, double vy, double wz, double stamp_s)
{
  has_nav_ = true;
  nav_vx_ = vx;
  nav_vy_ = vy;
  nav_wz_ = wz;
  nav_stamp_s_ = stamp_s;

}

void ChassisVelocityGate::onTransformedCommand(double vx, double vy, double wz, double stamp_s)
{
  has_transformed_ = true;
  transformed_vx_ = vx;
  transformed_vy_ = vy;
  transformed_wz_ = wz;
  transformed_stamp_s_ = stamp_s;
}

void ChassisVelocityGate::onNavCanceled(bool canceled, double stamp_s)
{
  // 电平语义：只看信号本身，不靠命令流推断。取消之后在途的非零命令照常到达，
  // 但它们**没有**解除闩锁的权力。
  nav_canceled_ = canceled;
  cancel_stamp_s_ = stamp_s;
}

void ChassisVelocityGate::onLocalizationState(int state, double stamp_s)
{
  has_localization_ = true;
  // 越界状态按 LOST 处理：不认识的健康状态不能当"健康"用。
  if (state < static_cast<int>(LocalizationState::kUninitialized) ||
      state > static_cast<int>(LocalizationState::kLost)) {
    localization_state_ = LocalizationState::kLost;
  } else {
    localization_state_ = static_cast<LocalizationState>(state);
  }
  localization_stamp_s_ = stamp_s;
}

void ChassisVelocityGate::setEstop(bool estop) { estop_ = estop; }

bool ChassisVelocityGate::isZero(double vx, double vy, double wz) const
{
  return std::abs(vx) < params_.zero_eps && std::abs(vy) < params_.zero_eps &&
         std::abs(wz) < params_.zero_eps;
}

GateOutput ChassisVelocityGate::resolve(double now_s) const
{
  GateOutput out;
  const auto deny = [&out](const char * reason) {
      out.vx_mps = 0.0;
      out.vy_mps = 0.0;
      out.wz_radps = 0.0;
      out.allowed = false;
      out.reason = reason;
      return out;
    };

  // 1) 急停最高优先：任何情况下都不放行。
  if (estop_) {
    return deny("ESTOP");
  }

  // 2) 定位。没收到健康状态 = 不知道能不能动，按不可动处理。
  if (!has_localization_) {
    return deny("LOCALIZATION_UNKNOWN");
  }
  switch (localization_state_) {
    case LocalizationState::kGlobalTracking:
      break;
    case LocalizationState::kDegraded:
      if (!params_.allow_degraded) {
        return deny("LOCALIZATION_DEGRADED");
      }
      break;
    case LocalizationState::kUninitialized:
      // 没有先验点云时 small_gicp 只发初始 map->odom，这**不是**重定位成功。
      return deny("LOCALIZATION_UNINITIALIZED");
    case LocalizationState::kOdomOnly:
      return deny("LOCALIZATION_ODOM_ONLY");
    case LocalizationState::kLost:
      return deny("LOCALIZATION_LOST");
  }

  // 3) 导航取消：闩锁到新的非零命令为止。
  if (nav_canceled_) {
    return deny("NAV_CANCELED");
  }

  // 4) 导航命令时效与零速。**这两条是"历史速度重放"的根治点**：
  //    导航命令为零/超时，就输出零，无论上游重放什么。
  if (!has_nav_) {
    return deny("NO_NAV_COMMAND");
  }
  if (now_s - nav_stamp_s_ > params_.command_timeout_s) {
    return deny("NAV_COMMAND_TIMEOUT");
  }
  if (isZero(nav_vx_, nav_vy_, nav_wz_)) {
    return deny("NAV_COMMAND_ZERO");
  }

  // 5) 变换时效。
  if (!has_transformed_) {
    return deny("NO_TRANSFORM");
  }
  if (now_s - transformed_stamp_s_ > params_.transform_timeout_s) {
    return deny("TRANSFORM_TIMEOUT");
  }

  // 6) 守恒检查：绕 z 旋转不改 (vx, vy) 的模，wz 只差一个期望自转。
  //    不满足 => 拿到的不是当前这条命令的变换结果（多半是历史重放），拒绝。
  const double nav_norm = std::hypot(nav_vx_, nav_vy_);
  const double transformed_norm = std::hypot(transformed_vx_, transformed_vy_);
  const double tol = std::max(params_.conservation_tol, 0.0);
  if (std::abs(nav_norm - transformed_norm) > tol) {
    return deny("TRANSFORM_MISMATCH");
  }
  const double expected_wz = nav_wz_ + params_.expected_spin_radps;
  if (std::abs(transformed_wz_ - expected_wz) > tol) {
    // 自转参数配错会走到这里：底盘会莫名其妙转起来，宁可停下。
    return deny("WZ_MISMATCH");
  }

  // 7) 全过：放行变换后的命令（含 fake_vel_transform 的帧修正）。
  out.vx_mps = transformed_vx_;
  out.vy_mps = transformed_vy_;
  out.wz_radps = transformed_wz_;
  out.allowed = true;
  out.reason = "PASS";
  return out;
}

std::string ChassisVelocityGate::describe() const
{
  std::string text = "localization=";
  text += has_localization_ ? localizationStateName(localization_state_) : "UNKNOWN";
  text += " estop=";
  text += estop_ ? "1" : "0";
  text += " canceled=";
  text += nav_canceled_ ? "1" : "0";
  text += " nav=";
  text += has_nav_ ? "1" : "0";
  return text;
}

}  // namespace nvwa::navigation

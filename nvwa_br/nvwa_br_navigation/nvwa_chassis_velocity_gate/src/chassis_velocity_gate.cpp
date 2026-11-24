#include "nvwa_chassis_velocity_gate/chassis_velocity_gate.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::navigation
{

namespace
{
constexpr double kTwoPi = 2.0 * M_PI;

double wrapRad(double angle)
{
  while (angle > M_PI) {
    angle -= kTwoPi;
  }
  while (angle < -M_PI) {
    angle += kTwoPi;
  }
  return angle;
}
}  // namespace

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

bool ChassisVelocityGate::allFinite(double a, double b, double c)
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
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
  has_yaw_offset_ = false;
  last_yaw_offset_rad_ = 0.0;
  offset_inconsistent_ = false;
  fault_active_ = false;
  rearm_stamp_s_ = 0.0;
}

void ChassisVelocityGate::clearHistory()
{
  // 控制权切换 / 故障时清空历史指令：不允许旧指令在恢复后被复用。
  has_nav_ = false;
  nav_vx_ = nav_vy_ = nav_wz_ = 0.0;
  nav_stamp_s_ = 0.0;
  has_transformed_ = false;
  transformed_vx_ = transformed_vy_ = transformed_wz_ = 0.0;
  transformed_stamp_s_ = 0.0;
  has_yaw_offset_ = false;
  offset_inconsistent_ = false;
}

void ChassisVelocityGate::onNavCommand(double vx, double vy, double wz, double stamp_s)
{
  // 非有限数/非法时间戳**不写入**：写进去会污染后续所有判定
  // （NaN 参与比较恒为 false，"零速"和"超时"检查会同时失效）。
  if (!allFinite(vx, vy, wz) || !std::isfinite(stamp_s)) {
    return;
  }
  has_nav_ = true;
  nav_vx_ = vx;
  nav_vy_ = vy;
  nav_wz_ = wz;
  nav_stamp_s_ = stamp_s;
}

void ChassisVelocityGate::onTransformedCommand(double vx, double vy, double wz, double stamp_s)
{
  if (!allFinite(vx, vy, wz) || !std::isfinite(stamp_s)) {
    return;
  }

  // 每帧重新评估：只有**本帧**的偏移跳变才判为不一致。
  offset_inconsistent_ = false;

  // 旋转偏移连续性：变换结果是导航命令绕 z 旋转 yaw 后的向量，
  // 所以 atan2 之差 = 底盘世界朝向，物理连续。
  //
  // 为什么仅靠幅值守恒不够：v1=(1,0) 与 v2=(0,1) 模长都是 1，
  // 若上游重放了 v1 而导航已切到 v2，幅值检查会放行一条方向完全错误的速度。
  const double nav_norm = std::hypot(nav_vx_, nav_vy_);
  const double transformed_norm = std::hypot(vx, vy);
  if (has_nav_ && nav_norm > params_.zero_eps && transformed_norm > params_.zero_eps) {
    const double offset = wrapRad(std::atan2(vy, vx) - std::atan2(nav_vy_, nav_vx_));
    if (has_yaw_offset_ &&
        std::abs(wrapRad(offset - last_yaw_offset_rad_)) > params_.max_yaw_offset_jump_rad) {
      // 偏移一帧跳太多：这不是同一条命令的变换结果。
      // **不更新** last_yaw_offset_rad_，否则下一帧正确的值会被连带判错。
      offset_inconsistent_ = true;
    } else {
      last_yaw_offset_rad_ = offset;
      has_yaw_offset_ = true;
    }
  }

  has_transformed_ = true;
  transformed_vx_ = vx;
  transformed_vy_ = vy;
  transformed_wz_ = wz;
  transformed_stamp_s_ = stamp_s;
}

void ChassisVelocityGate::onNavCanceled(bool canceled, double stamp_s)
{
  // 电平语义：只看信号本身，不靠命令流推断。
  const bool engaged = canceled && !nav_canceled_;
  nav_canceled_ = canceled;
  cancel_stamp_s_ = stamp_s;
  if (engaged) {
    // 取消生效：立刻丢弃历史指令，恢复后必须重新授权。
    clearHistory();
  }
}

void ChassisVelocityGate::onLocalizationState(int state, double stamp_s)
{
  if (!std::isfinite(stamp_s)) {
    return;
  }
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

void ChassisVelocityGate::setEstop(bool estop)
{
  const bool engaged = estop && !estop_;
  estop_ = estop;
  if (engaged) {
    clearHistory();
  }
}

bool ChassisVelocityGate::isZero(double vx, double vy, double wz) const
{
  return std::abs(vx) < params_.zero_eps && std::abs(vy) < params_.zero_eps &&
         std::abs(wz) < params_.zero_eps;
}

bool ChassisVelocityGate::localizationAllows() const
{
  switch (localization_state_) {
    case LocalizationState::kGlobalTracking:
      return true;
    case LocalizationState::kDegraded:
      return params_.allow_degraded;
    default:
      return false;
  }
}

bool ChassisVelocityGate::stampTrusted(double stamp_s, double now_s) const
{
  // 时间戳必须有限，且不能显著超前于 now：
  // 超前时间戳会让 age 变负，"超时"判定永远不成立——等于把 dead-man 开关短路。
  return std::isfinite(stamp_s) && stamp_s <= now_s + std::max(params_.max_future_skew_s, 0.0);
}

GateOutput ChassisVelocityGate::resolve(double now_s)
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
  // 故障态：记下"刚刚发生故障"，供解除后的重授权判定使用。
  const auto fault = [this]() {
      fault_active_ = true;
      return true;
    };

  if (!std::isfinite(now_s)) {
    return deny("CLOCK_INVALID");
  }

  // 1) 急停最高优先：任何情况下都不放行。
  if (estop_) {
    fault();
    return deny("ESTOP");
  }

  // 2) 定位。没收到健康状态 = 不知道能不能动，按不可动处理。
  if (!has_localization_) {
    fault();
    return deny("LOCALIZATION_UNKNOWN");
  }
  if (!stampTrusted(localization_stamp_s_, now_s)) {
    fault();
    return deny("LOCALIZATION_TIMESTAMP_INVALID");
  }
  // **健康状态有寿命**：定位节点崩溃后，最后一条 GLOBAL_TRACKING 会一直留着，
  // 不检查时效就等于"车在以为自己知道在哪的状态下继续跑"。
  if (now_s - localization_stamp_s_ > params_.localization_timeout_s) {
    fault();
    return deny("LOCALIZATION_STALE");
  }
  switch (localization_state_) {
    case LocalizationState::kGlobalTracking:
      break;
    case LocalizationState::kDegraded:
      if (!params_.allow_degraded) {
        fault();
        return deny("LOCALIZATION_DEGRADED");
      }
      break;
    case LocalizationState::kUninitialized:
      // 没有先验点云时 small_gicp 只发初始 map->odom，这**不是**重定位成功。
      fault();
      return deny("LOCALIZATION_UNINITIALIZED");
    case LocalizationState::kOdomOnly:
      fault();
      return deny("LOCALIZATION_ODOM_ONLY");
    case LocalizationState::kLost:
      fault();
      return deny("LOCALIZATION_LOST");
  }

  // 3) 导航取消：闩锁到显式解除为止。
  if (nav_canceled_) {
    fault();
    return deny("NAV_CANCELED");
  }

  // 到这里说明没有故障。若刚从故障中恢复，记下恢复时刻：
  // 之后必须在恢复**之后**收到新的导航命令才放行。
  if (fault_active_) {
    fault_active_ = false;
    rearm_stamp_s_ = now_s;
  }
  if (rearm_stamp_s_ > 0.0 && (!has_nav_ || nav_stamp_s_ <= rearm_stamp_s_)) {
    return deny("AWAITING_REAUTH");
  }

  // 4) 导航命令时效与零速。**这两条是"历史速度重放"的根治点**：
  //    导航命令为零/超时，就输出零，无论上游重放什么。
  if (!has_nav_) {
    return deny("NO_NAV_COMMAND");
  }
  if (!stampTrusted(nav_stamp_s_, now_s)) {
    return deny("NAV_TIMESTAMP_INVALID");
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
  if (!stampTrusted(transformed_stamp_s_, now_s)) {
    return deny("TRANSFORM_TIMESTAMP_INVALID");
  }
  if (now_s - transformed_stamp_s_ > params_.transform_timeout_s) {
    return deny("TRANSFORM_TIMEOUT");
  }

  // 6) 守恒检查：绕 z 旋转不改 (vx, vy) 的模，wz 只差一个期望自转。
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

  // 7) 旋转连续性：幅值对得上但方向跳变 = 另一条命令的重放。
  if (offset_inconsistent_) {
    return deny("TRANSFORM_INCONSISTENT");
  }

  // 8) 全过：放行变换后的命令（含 fake_vel_transform 的帧修正）。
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
  text += " rearm_pending=";
  text += (rearm_stamp_s_ > 0.0 && (!has_nav_ || nav_stamp_s_ <= rearm_stamp_s_)) ? "1" : "0";
  return text;
}

}  // namespace nvwa::navigation

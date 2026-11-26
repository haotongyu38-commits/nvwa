#include "nvwa_localization_health/health_fusion.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace nvwa::localization
{

namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
}  // namespace

const char * healthStateName(int state)
{
  switch (static_cast<HealthState>(state)) {
    case HealthState::kUninitialized:
      return "UNINITIALIZED";
    case HealthState::kOdomOnly:
      return "ODOM_ONLY";
    case HealthState::kGlobalTracking:
      return "GLOBAL_TRACKING";
    case HealthState::kDegraded:
      return "DEGRADED";
    case HealthState::kLost:
      return "LOST";
  }
  return "UNKNOWN";
}

int HealthFusion::severity(int state)
{
  // 严重度：GLOBAL_TRACKING 最好，LOST 最坏。
  switch (static_cast<HealthState>(state)) {
    case HealthState::kGlobalTracking:
      return 0;
    case HealthState::kDegraded:
      return 1;
    case HealthState::kOdomOnly:
      return 2;
    case HealthState::kUninitialized:
      return 3;
    case HealthState::kLost:
      return 4;
  }
  // 不认识的状态按最坏处理：不认识的健康状态不能当"健康"用。
  return 5;
}

void HealthFusion::reset() { reset(FusionParams{}); }

void HealthFusion::reset(const FusionParams & params)
{
  params_ = params;
  odom_ = SourceHealth{};
  watchdog_ = SourceHealth{};
}

void HealthFusion::onOdomHealth(
  int state, double stamp_s, float position_std_m, float yaw_std_rad,
  bool odom_valid, bool global_pose_valid, std::string reason)
{
  if (!std::isfinite(stamp_s)) {
    return;  // 非法时间戳不写入，否则"新鲜度"判定会被污染
  }
  odom_.received = true;
  odom_.state = state;
  odom_.stamp_s = stamp_s;
  odom_.position_std_m = position_std_m;
  odom_.yaw_std_rad = yaw_std_rad;
  odom_.odom_valid = odom_valid;
  odom_.global_pose_valid = global_pose_valid;
  odom_.reason = std::move(reason);
}

void HealthFusion::onWatchdogHealth(
  int state, double stamp_s, float position_std_m, float yaw_std_rad,
  bool odom_valid, bool global_pose_valid, std::string reason)
{
  if (!std::isfinite(stamp_s)) {
    return;
  }
  watchdog_.received = true;
  watchdog_.state = state;
  watchdog_.stamp_s = stamp_s;
  watchdog_.position_std_m = position_std_m;
  watchdog_.yaw_std_rad = yaw_std_rad;
  watchdog_.odom_valid = odom_valid;
  watchdog_.global_pose_valid = global_pose_valid;
  watchdog_.reason = std::move(reason);
}

bool HealthFusion::usable(
  const SourceHealth & source, const char * tag, double now_s, FusedHealth & out) const
{
  const auto unknown = [&out](std::string reason) {
      out.state = static_cast<std::uint8_t>(HealthState::kUninitialized);
      out.position_std_m = kNaN;   // UNKNOWN：不知道误差多大
      out.yaw_std_rad = kNaN;
      out.registration_position_std_m = kNaN;
      out.registration_yaw_std_rad = kNaN;
      out.odom_position_std_m = kNaN;
      out.odom_yaw_std_rad = kNaN;
      out.uncertainty_complete = false;
      out.odom_valid = false;
      out.global_pose_valid = false;
      out.reason = std::move(reason);
      return false;
    };

  if (!source.received) {
    // 少一个来源就下结论，等于自己骗自己。
    return unknown(std::string(tag) + "_HEALTH_MISSING");
  }
  if (source.stamp_s > now_s + std::max(params_.max_future_skew_s, 0.0)) {
    // 超前时间戳会让 age 变负，过期判定永远不成立 —— 相当于把开关短路。
    return unknown(std::string(tag) + "_TIMESTAMP_INVALID");
  }
  if (now_s - source.stamp_s > params_.source_timeout_s) {
    return unknown(std::string(tag) + "_HEALTH_STALE");
  }
  // 负标准差不是"很小"，是非法值。标准差只可能来自 sqrt，必然是 NaN 或 ≥0；
  // 出现负值说明上游把方差和标准差搞混了，或者这个数字是编的。
  if ((std::isfinite(source.position_std_m) && source.position_std_m < 0.0F) ||
    (std::isfinite(source.yaw_std_rad) && source.yaw_std_rad < 0.0F))
  {
    return unknown(std::string(tag) + "_UNCERTAINTY_INVALID");
  }
  // 状态与自己报的有效位矛盾：自报 GLOBAL_TRACKING 却说全局位姿无效。
  // 一条来源内部就自相矛盾时，它的 state 不能采信。
  if (source.state == static_cast<int>(HealthState::kGlobalTracking) &&
    !source.global_pose_valid)
  {
    return unknown(std::string(tag) + "_STATE_VALIDITY_CONTRADICTION");
  }
  return true;
}

FusedHealth HealthFusion::fuse(double now_s) const
{
  FusedHealth out;

  if (!std::isfinite(now_s)) {
    out.state = static_cast<std::uint8_t>(HealthState::kUninitialized);
    out.position_std_m = kNaN;
    out.yaw_std_rad = kNaN;
    out.reason = "CLOCK_INVALID";
    return out;
  }

  if (!usable(odom_, "ODOM", now_s, out)) {
    return out;
  }

  // 纯里程计模式：Watchdog 缺位是**预期**，不是故障。
  //
  // 这一支存在的理由很具体：没有先验图时不会起 small_gicp，也就没有
  // map->odom，Watchdog 会报 NO_DATA 且 odom_valid=false。若照常融合，
  // 好用的里程计会被判成"无效"、状态被拉到 UNINITIALIZED——
  // 里程计明明在正常工作，系统却说不知道在哪，等于把唯一可用的定位否掉了。
  if (!params_.require_global_localization) {
    out.state = static_cast<std::uint8_t>(
      odom_.state >= static_cast<int>(HealthState::kUninitialized) &&
      odom_.state <= static_cast<int>(HealthState::kLost) ?
      odom_.state : static_cast<int>(HealthState::kLost));
    out.reason = odom_.reason.empty() ? healthStateName(odom_.state) : odom_.reason;
    // 纯里程计部署下 GLOBAL_TRACKING 是**自相矛盾**的：没有先验图就没有全局定位。
    // 出现它只可能是模式配错（比如聚合器说 odom-only，适配器却跑 prior_gicp）。
    // 与其透传一个"有全局位姿"的状态，不如老实降成 ODOM_ONLY。
    if (out.state == static_cast<std::uint8_t>(HealthState::kGlobalTracking)) {
      out.state = static_cast<std::uint8_t>(HealthState::kOdomOnly);
      out.reason = "TRACKING_REQUIRES_PRIOR_MAP";
    }
    // 纯里程计：没有全局配准分量，总数就只能是局部里程计那一份。
    // 它当前也未标定（NaN），所以仍不许声称精确——这正是"还没测出来
    // 就不放行精确任务"的含义。
    out.registration_position_std_m = kNaN;
    out.registration_yaw_std_rad = kNaN;
    out.odom_position_std_m = odom_.odom_valid ? odom_.position_std_m : kNaN;
    out.odom_yaw_std_rad = odom_.odom_valid ? odom_.yaw_std_rad : kNaN;
    out.uncertainty_complete = false;
    out.position_std_m = odom_.position_std_m;   // NaN 照常传播（未知就是未知）
    out.yaw_std_rad = odom_.yaw_std_rad;
    out.odom_valid = odom_.odom_valid;
    // 纯里程计没有全局位姿。即使来源自称有，也不放行——
    // 没有先验图就没有全局定位，这是事实，不是配置问题。
    out.global_pose_valid = false;

    // 唯一例外：重定位其实在跑而且报了真故障时，仍取更坏。
    // 否则一次"模式写错"就能把正在失败的 GICP 悄悄藏起来。
    FusedHealth probe;
    if (usable(watchdog_, "WATCHDOG", now_s, probe) &&
      (watchdog_.state == static_cast<int>(HealthState::kDegraded) ||
      watchdog_.state == static_cast<int>(HealthState::kLost)) &&
      severity(watchdog_.state) > severity(out.state))
    {
      out.state = static_cast<std::uint8_t>(watchdog_.state);
      out.reason = watchdog_.reason.empty() ? healthStateName(watchdog_.state) : watchdog_.reason;
      out.position_std_m = kNaN;
      out.yaw_std_rad = kNaN;
      out.odom_valid = false;
    }
    return out;
  }

  if (!usable(watchdog_, "WATCHDOG", now_s, out)) {
    return out;
  }

  // 取更坏的那个：只要有一条来源说定位不可信，融合结果就不可信。
  const SourceHealth & worse =
    severity(odom_.state) >= severity(watchdog_.state) ? odom_ : watchdog_;

  // 越界状态归一化：下游是 switch(state) 的，透传一个 99 等于给他们一个
  // 谁都不认识的值。不认识 = 最坏 = LOST（与闸门侧一致）。
  const int raw_state = worse.state;
  const bool known = raw_state >= static_cast<int>(HealthState::kUninitialized) &&
    raw_state <= static_cast<int>(HealthState::kLost);
  out.state = static_cast<std::uint8_t>(
    known ? raw_state : static_cast<int>(HealthState::kLost));
  out.reason = worse.reason.empty() ? healthStateName(worse.state) : worse.reason;

  // 两个来源都说有效才算有效。必须在合成不确定度**之前**算好：
  // 合成公式要用 global_pose_valid 决定"有没有全局位姿"。
  out.odom_valid = odom_.odom_valid && watchdog_.odom_valid;
  out.global_pose_valid = odom_.global_pose_valid && watchdog_.global_pose_valid;

  // 不确定性：按物理关系分三个量，**不跨语义混算**。
  //
  // 适配器报的是"局部里程计自身漂多少"，Watchdog 报的是"map->odom 这个
  // 全局变换有多准"。它们不是同一个量，取 max 没有物理意义；
  // 而"任一 NaN 就传播 NaN"会让恒为 NaN 的局部量把已经测出来的全局量
  // 永远抹掉（A53-F07）。
  //
  // 全局位姿 = map->odom ∘ odom->base
  //   σ_total² ≈ σ_registration² + σ_odom²   （两者独立近似）
  out.registration_position_std_m =
    watchdog_.global_pose_valid ? watchdog_.position_std_m : kNaN;
  out.registration_yaw_std_rad =
    watchdog_.global_pose_valid ? watchdog_.yaw_std_rad : kNaN;
  out.odom_position_std_m = odom_.odom_valid ? odom_.position_std_m : kNaN;
  out.odom_yaw_std_rad = odom_.odom_valid ? odom_.yaw_std_rad : kNaN;

  const bool complete =
    std::isfinite(out.registration_position_std_m) &&
    std::isfinite(out.odom_position_std_m) &&
    std::isfinite(out.registration_yaw_std_rad) &&
    std::isfinite(out.odom_yaw_std_rad);
  out.uncertainty_complete = complete;

  if (out.global_pose_valid && complete) {
    out.position_std_m = std::sqrt(
      out.registration_position_std_m * out.registration_position_std_m +
      out.odom_position_std_m * out.odom_position_std_m);
    out.yaw_std_rad = std::sqrt(
      out.registration_yaw_std_rad * out.registration_yaw_std_rad +
      out.odom_yaw_std_rad * out.odom_yaw_std_rad);
  } else {
    // 缺一半就是未知。绝不拿一个未测量的量去凑总数。
    out.position_std_m = kNaN;
    out.yaw_std_rad = kNaN;
    if (out.global_pose_valid && !complete) {
      out.reason = "GLOBAL_UNCERTAINTY_INCOMPLETE";
    }
  }

  return out;
}

}  // namespace nvwa::localization

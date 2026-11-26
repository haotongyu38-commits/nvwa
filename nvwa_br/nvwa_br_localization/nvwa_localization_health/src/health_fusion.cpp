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

  // 不确定性：任一条是 NaN（UNKNOWN）就传播 NaN——未知不能被"另一条看着还行"
  // 平均掉；两条都有测量值时取较大者（保守）。
  const bool any_unknown =
    !std::isfinite(odom_.position_std_m) || !std::isfinite(watchdog_.position_std_m);
  out.position_std_m = any_unknown ?
    kNaN : std::max(odom_.position_std_m, watchdog_.position_std_m);
  const bool yaw_unknown =
    !std::isfinite(odom_.yaw_std_rad) || !std::isfinite(watchdog_.yaw_std_rad);
  out.yaw_std_rad = yaw_unknown ?
    kNaN : std::max(odom_.yaw_std_rad, watchdog_.yaw_std_rad);

  // 两个来源都说有效才算有效。
  out.odom_valid = odom_.odom_valid && watchdog_.odom_valid;
  out.global_pose_valid = odom_.global_pose_valid && watchdog_.global_pose_valid;
  return out;
}

}  // namespace nvwa::localization

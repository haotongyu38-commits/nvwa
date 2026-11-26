// 定位健康状态的**唯一权威出口**（A-03）。
//
// 问题
// ----
// 在加这个包之前，健康状态有两条互不相干的通路：
//
//   point_lio_adapter  -> /br/localization/health     （12 个消费者订这条）
//   localization_watchdog -> /br/localization/wd_health （只有自己看）
//
// 底盘速度闸门订的是第一条。于是 Watchdog 明明检测到全局定位漂移，
// 它的结论也**到不了**闸门——定位已经不可信，车还在跑。
//
// 做法
// ----
// 不改成"让每个消费者自己订两个话题"（那只是把问题复制 12 份），而是加一个
// 聚合器，独占发布 `/br/localization/health`：
//
//   point_lio_adapter  -> /br/localization/health_odom ─┐
//                                                        ├─> 聚合器 -> /br/localization/health
//   localization_watchdog -> /br/localization/wd_health ─┘
//
// 12 个消费者一行都不用改，自动拿到融合结论。
//
// 融合规则（宁可保守）
// --------------------
// 1. 任一来源缺失/过期/时间戳非法 -> UNINITIALIZED（= 不知道，按不可动处理）。
//    两个来源缺一个就下结论，等于自己骗自己。
// 2. 否则取**更坏**的那个状态（严重度：GLOBAL_TRACKING < DEGRADED < ODOM_ONLY
//    < UNINITIALIZED < LOST）。
// 3. 不确定性：任一来源是 NaN（UNKNOWN）就传播 NaN；否则取两者较大值。
//    未知不能被"另一个来源看起来还行"给平均掉。
#pragma once

#include <cstdint>
#include <string>

namespace nvwa::localization
{

// 与 nvwa_interfaces/msg/LocalizationHealth 的 state 字段一一对应。
enum class HealthState : int
{
  kUninitialized = 0,
  kOdomOnly = 1,
  kGlobalTracking = 2,
  kDegraded = 3,
  kLost = 4,
};

struct FusionParams
{
  // 单个来源超过这个时间没有更新就判为过期。
  double source_timeout_s = 0.3;
  // 时间戳比 now 超前超过这个值时判为非法（时钟跳变 / 伪造）。
  double max_future_skew_s = 0.05;
  // 是否要求"全局定位"参与健康判定。
  //
  // true（默认，重定位模式）：两条来源缺一不可——上面第 1 条规则。
  // false（纯里程计模式）：没有先验图、没有 small_gicp、没有 map->odom，
  //   Watchdog 的缺位是**预期**而不是故障。此时：
  //     * 里程计来源独自决定状态（正常就是 ODOM_ONLY）；
  //     * odom_valid 只由里程计来源决定（否则好用的里程计会被误报无效）；
  //     * global_pose_valid **恒为 false**——纯里程计没有全局位姿，
  //       无论来源自称什么都不放行；
  //     * 唯一例外：Watchdog 确实在报 DEGRADED/LOST 时仍取更坏——
  //       那说明重定位其实在跑而且出了问题，是真故障，不能被"模式"掩盖。
  bool require_global_localization = true;
};

// 单条来源的一次观测。
struct SourceHealth
{
  bool received = false;
  int state = static_cast<int>(HealthState::kUninitialized);
  double stamp_s = 0.0;
  float position_std_m = 0.0F;
  float yaw_std_rad = 0.0F;
  bool odom_valid = false;
  bool global_pose_valid = false;
  std::string reason;
};

struct FusedHealth
{
  std::uint8_t state = static_cast<std::uint8_t>(HealthState::kUninitialized);
  float position_std_m = 0.0F;
  float yaw_std_rad = 0.0F;
  bool odom_valid = false;
  bool global_pose_valid = false;
  std::string reason = "UNINITIALIZED";
};

class HealthFusion
{
public:
  void reset();
  void reset(const FusionParams & params);

  void onOdomHealth(
    int state, double stamp_s, float position_std_m, float yaw_std_rad,
    bool odom_valid, bool global_pose_valid, std::string reason);
  void onWatchdogHealth(
    int state, double stamp_s, float position_std_m, float yaw_std_rad,
    bool odom_valid, bool global_pose_valid, std::string reason);

  FusedHealth fuse(double now_s) const;

  const FusionParams & params() const { return params_; }
  const SourceHealth & odomHealth() const { return odom_; }
  const SourceHealth & watchdogHealth() const { return watchdog_; }

  // 严重度：数值越大越坏。用于"取更坏的那个"。
  static int severity(int state);

private:
  // 单条来源是否可用于融合；不可用时写 out 并返回 false。
  bool usable(
    const SourceHealth & source, const char * tag, double now_s, FusedHealth & out) const;

  FusionParams params_{};
  SourceHealth odom_{};
  SourceHealth watchdog_{};
};

const char * healthStateName(int state);

}  // namespace nvwa::localization

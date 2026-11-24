// 定位链路监视器核心（A06/A07 外围）。
//
// 为什么从外部做：上游 `small_gicp_relocalization` 只发布 map->odom 的 TF，
// 不发布任何话题，信息矩阵 H 拿不到。按项目规则，上游代码只当教科书不改写，
// 所以就在外围把**能观测到的**信号盯住：
//
//   - map->odom 的更新是否停止（TF 陈旧）
//   - 每次更新的跳变量（单帧突跳 = 错误配准）
//   - 静止时 map->odom 的累积漂移（车没动但修正量一直在涨 = 定位在慢慢漂）
//
// 这些都是"从外面看得见"的量，不需要侵入上游。
#ifndef NVWA_LOCALIZATION_WATCHDOG__WATCHDOG_CORE_HPP_
#define NVWA_LOCALIZATION_WATCHDOG__WATCHDOG_CORE_HPP_

#include <cstdint>

#include <Eigen/Geometry>

namespace nvwa
{
namespace watchdog
{

struct WatchdogParams
{
  /// map->odom 超过这么久没更新就判陈旧。
  double tf_timeout_s = 1.0;
  /// 单次修正量超过它判为突跳（米）。
  double max_correction_m = 0.5;
  /// 单次修正的偏航超过它判为突跳（度）。
  double max_correction_yaw_deg = 20.0;
  /// 判"机器人静止"的速度阈值（m/s，来自里程计速度）。
  double static_linear_eps = 0.02;
  /// 静止判定需要连续多少帧。
  int static_frames = 10;
  /// 静止期间累积修正量超过它判为漂移（米）。
  double static_drift_limit_m = 0.15;
  /// 先验点云是否可用。为 false 时**永远不许**报 GLOBAL_TRACKING：
  /// 没有先验图就没有全局定位，small_gicp 只会把初始位姿原样发成 map->odom。
  bool prior_map_available = true;
  /// map->odom 连续多少帧恰好等于单位变换就判为"没有全局修正"。
  ///
  /// 为什么需要它：没有先验点云时，small_gicp 仍然以固定频率发布 map->odom，
  /// 值恒为 init_pose（默认单位阵）。TF 在更新、时间戳在走，看起来"活着"，
  /// 实际上一次配准都没发生。真配准的修正量几乎不可能连续几十帧恰好为零。
  int identity_correction_frames = 40;
};

/// 监视器输出。`state` 直接映射到 nvwa_interfaces/LocalizationHealth.state。
struct WatchdogReport
{
  bool has_tf = false;
  bool tf_stale = true;
  double tf_age_s = 0.0;
  double last_correction_m = 0.0;
  double last_correction_yaw_deg = 0.0;
  double static_drift_m = 0.0;
  std::uint64_t updates = 0;
  std::uint64_t jump_count = 0;
  bool stationary = false;
  /// map->odom 连续为单位变换的帧数（无先验图/未配准的指纹）。
  int identity_frames = 0;
  /// 0=UNINITIALIZED 1=ODOM_ONLY 2=GLOBAL_TRACKING 3=DEGRADED 4=LOST
  std::uint8_t state = 0;
  const char * reason = "NO_DATA";
};

/// 纯逻辑，不依赖 rclcpp，便于离线回放与单测。
class WatchdogCore
{
public:
  WatchdogCore() = default;
  explicit WatchdogCore(const WatchdogParams & params) : params_(params) {}

  /// 收到一次 map->odom 更新。`now_s` 是本次更新时刻。
  void onCorrection(const Eigen::Isometry3d & map_to_odom, double now_s);

  /// 收到一次里程计速度（用于判静止）。
  void onVelocity(double linear_speed, double now_s);

  /// 周期调用，刷新陈旧与漂移判定。
  void tick(double now_s);

  const WatchdogReport & report() const {return report_;}

  const WatchdogParams & params() const {return params_;}

  void reset();

  /// 带参数重置（节点启动/改参数后调用）。
  void reset(const WatchdogParams & params);

private:
  void refresh(double now_s);

  WatchdogParams params_{};
  WatchdogReport report_{};

  bool has_last_correction_ = false;
  Eigen::Isometry3d last_correction_ = Eigen::Isometry3d::Identity();
  double last_correction_time_s_ = 0.0;
  /// 静止起点时的修正量，用来算累积漂移
  bool drift_anchor_valid_ = false;
  Eigen::Isometry3d drift_anchor_ = Eigen::Isometry3d::Identity();
  int static_frames_ = 0;
  int identity_frames_ = 0;
};

}  // namespace watchdog
}  // namespace nvwa

#endif  // NVWA_LOCALIZATION_WATCHDOG__WATCHDOG_CORE_HPP_

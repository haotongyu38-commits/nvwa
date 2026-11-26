// 定位链路监视器核心（A06/A07 外围）。
//
// 为什么从外部做：上游 `small_gicp_relocalization` 只发布 map->odom 的 TF，
// 不发布任何话题，信息矩阵 H 拿不到。按项目规则，上游代码只当教科书不改写，
// 所以就在外围把**能观测到的**信号盯住：
//
//   - map->odom 的更新是否停止（TF 源时间戳陈旧）
//   - 每次更新的跳变量（单帧突跳 = 错误配准）
//   - 静止时 map->odom 的累积漂移（车没动但修正量一直在涨 = 定位在慢慢漂）
//   - 更新周期是否变慢（配准跟不上 -> A-06 症状）
//
// ## 边界：这里是"未发现异常"，不是"定位可信"
//
// 这些全是**外围代理指标**。它们无法区分下面两种情况：
//
//   A. 机器人恰好在初始位姿，GICP 成功；
//   B. GICP 从未运行，只把 init_pose 原样发成 map->odom。
//
// 两者的 `map->odom` 完全一样。能把 A/B 分开的只有配准证据
// （inlier 数 / 位姿协方差 / H 退化程度），而那在配准器内部。
//
// 因此：
//   * `identity_frames`（连续为单位阵）**只是诊断量**，不参与状态判定；
//   * 只有 `RegistrationEvidenceGate` 判为 `verified` 时才允许 GLOBAL_TRACKING；
//     没有证据 = MISSING = 天花板 DEGRADED。**没有任何人工开关可替代它。**
//
// 详见 docs/lidar/registration_evidence_contract.md。
#ifndef NVWA_LOCALIZATION_WATCHDOG__WATCHDOG_CORE_HPP_
#define NVWA_LOCALIZATION_WATCHDOG__WATCHDOG_CORE_HPP_

#include <array>
#include <cstdint>
#include <limits>
#include <string>

#include <Eigen/Geometry>

#include "nvwa_localization_watchdog/registration_evidence_gate.hpp"

namespace nvwa
{
namespace watchdog
{

struct WatchdogParams
{
  /// map->odom 的**源时间戳**超过这么久没更新就判陈旧。
  ///
  /// 判的是 TF 自带的采集时间，不是"Watchdog 什么时候读到它"——
  /// 否则一份挂了两分钟的旧 TF 只要刚被读到就会被当成新鲜数据。
  double tf_timeout_s = 1.0;
  /// 单次修正量超过它判为突跳（米）。
  double max_correction_m = 0.5;
  /// 单次修正的偏航超过它判为突跳（度）。
  double max_correction_yaw_deg = 20.0;
  /// 判"机器人静止"的线速度阈值（m/s，取速度**矢量的模长**）。
  ///
  /// 四舵轮可以纯横移，也可以原地旋转。只看 `linear.x` 会把
  /// "vx=0、vy=1 m/s 的横移"和"wz=1 rad/s 的原地转"都判成静止，
  /// 于是静止漂移检测会在车实际上正在动的时候误报（或反过来漏报）。
  double static_linear_eps = 0.02;
  /// 判"机器人静止"的角速度阈值（rad/s，取模长）。约 2.9°/s。
  double static_angular_eps = 0.05;
  /// 里程计超过这么久没有新消息就撤销"静止"结论（秒）。
  ///
  /// 断流的里程计给出的最后一条"速度为 0"不能一直代表现在。
  double odom_timeout_s = 0.5;
  /// 静止判定需要连续多少帧。
  int static_frames = 10;
  /// 静止期间累积修正量超过它判为漂移（米）。
  double static_drift_limit_m = 0.15;
  /// 先验点云是否可用。为 false 时**永远不许**报 GLOBAL_TRACKING：
  /// 没有先验图就没有全局定位，small_gicp 只会把初始位姿原样发成 map->odom。
  bool prior_map_available = true;
  /// map->odom 连续多少帧恰好等于单位变换就记一次诊断（**不参与状态判定**）。
  ///
  /// 为什么只作诊断：单位阵同时对应"配准成功且恰在初始位姿"和"从未配准"，
  /// 一个无法区分两者的指标不能承担安全决策职责。
  int identity_correction_frames = 40;
  /// 连续多少次"错误配准"就升级为 LOST。
  ///
  /// 单次突跳只判 DEGRADED（可能是正常的重定位收敛）；但**连续**突跳说明配准
  /// 一直在失败或一直在锁错解，这时候继续跑就是拿错误位姿导航。
  int max_consecutive_bad_corrections = 3;
  /// 配准周期超过它判为"配准太慢"（秒）。
  ///
  /// 任务书要求 GICP 不阻塞 Point-LIO。配准本身在配准器内部（上游代码，不改写），
  /// 但它变慢会**外部可见**：map->odom 的更新周期被拉长。
  /// 注意这只说明"配准跟不上了"，不能反推配准是否成功——那是配准证据的事。
  double registration_period_degraded_s = 0.5;
  /// 至少要攒够这么多次更新才判"太慢"，避免启动阶段误报。
  int min_period_samples = 10;
  /// 周期统计的滑动窗口长度。
  ///
  /// 必须是**滑动窗口**而不是从启动以来累计的平均：否则前面 100 次快速更新会把
  /// 后面 10 次明显变慢的样本稀释掉，性能退化被历史数据掩盖。
  int period_window = 30;
};

/// 监视器输出。`state` 直接映射到 nvwa_interfaces/LocalizationHealth.state。
struct WatchdogReport
{
  bool has_tf = false;
  bool tf_stale = true;
  /// TF **源时间戳**年龄：位姿本身有多旧。
  double tf_age_s = 0.0;
  /// 消息**接收**年龄：我们最后一次收到它是多久以前。
  ///
  /// 与源年龄分开记：接收年龄小但源年龄大，说明发布者还在发、内容却是旧的
  /// （典型的"定时器空转，位姿不更新"）。
  double tf_receipt_age_s = 0.0;
  double last_correction_m = 0.0;
  double last_correction_yaw_deg = 0.0;
  double static_drift_m = 0.0;
  std::uint64_t updates = 0;
  std::uint64_t jump_count = 0;
  bool stationary = false;
  /// map->odom 连续为单位变换的帧数（**诊断量**，不参与判定）。
  int identity_frames = 0;
  /// 连续错误配准次数（单次突跳 / 超阈修正）。
  int consecutive_bad = 0;
  /// 滑动窗口内的更新周期统计（TF_UPDATE_PERIOD，外部观测值）。
  double mean_period_s = 0.0;
  double p95_period_s = 0.0;
  double max_period_s = 0.0;
  int period_samples = 0;
  /// 配准证据门的判定（诊断用；只有 `evidence_verified` 能决定可信）。
  EvidenceStatus evidence_status = EvidenceStatus::kMissing;
  bool evidence_verified = false;
  /// 由**已校验**的配准协方差得到的全局位姿不确定度。
  ///
  /// 证据成立并且协方差通过校验时是真实数值；否则是 NaN（= UNKNOWN）。
  /// 绝不填 0——0 的语义是"完美精度"，下游会直接放行。
  double position_std_m = std::numeric_limits<double>::quiet_NaN();
  double yaw_std_rad = std::numeric_limits<double>::quiet_NaN();
  /// 里程计是否断流（断流后不承认"静止"结论）。
  bool odom_stale = true;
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

  /// 收到一次 map->odom 更新。
  ///
  /// `source_stamp_s` 是 TF 自带的采集时间，`receipt_s` 是我们读到它的时刻。
  /// 两者必须分开传：用接收时间当采集时间，旧 TF 会看起来永远是新鲜的。
  void onCorrection(
    const Eigen::Isometry3d & map_to_odom, double source_stamp_s, double receipt_s);

  /// 离线回放/单测用：源时间戳与接收时间相同。
  void onCorrection(const Eigen::Isometry3d & map_to_odom, double now_s);

  /// 收到一次真实配准证据（converged / inlier / 协方差 / 先验图版本）。
  ///
  /// 这是**唯一**能让健康状态达到 GLOBAL_TRACKING 的途径。
  /// 没有任何人工开关可以替代它：不知道配准是否成功，就不许声称定位可信。
  void onRegistrationEvidence(const EvidenceSample & sample, double receipt_s);

  /// 设定期望的先验图身份。为空则任何证据都判 PRIOR_MAP_MISMATCH。
  void setPriorMapId(std::string map_id);

  /// 收到一次里程计速度（三轴线速度 + 三轴角速度，用于判静止）。
  void onVelocity(
    const Eigen::Vector3d & linear,
    const Eigen::Vector3d & angular,
    double now_s);

  /// 兼容旧调用：只给纵向速度。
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
  void pushPeriod(double period_s);
  void recomputePeriodStats();

  WatchdogParams params_{};
  WatchdogReport report_{};
  RegistrationEvidenceGate evidence_{};
  double last_velocity_receipt_s_ = std::numeric_limits<double>::quiet_NaN();

  bool has_last_correction_ = false;
  Eigen::Isometry3d last_correction_ = Eigen::Isometry3d::Identity();
  double last_correction_source_s_ = 0.0;
  double last_correction_receipt_s_ = 0.0;
  /// 静止起点时的修正量，用来算累积漂移
  bool drift_anchor_valid_ = false;
  Eigen::Isometry3d drift_anchor_ = Eigen::Isometry3d::Identity();
  int static_frames_ = 0;
  int identity_frames_ = 0;
  int consecutive_bad_ = 0;

  // 周期滑动窗口（环形缓冲）
  static constexpr int kMaxPeriodWindow = 64;
  std::array<double, kMaxPeriodWindow> period_window_{};
  int period_count_ = 0;   // 已写入的有效样本数（<= 窗口长度）
  int period_head_ = 0;    // 下一个写入位置
};

}  // namespace watchdog
}  // namespace nvwa

#endif  // NVWA_LOCALIZATION_WATCHDOG__WATCHDOG_CORE_HPP_

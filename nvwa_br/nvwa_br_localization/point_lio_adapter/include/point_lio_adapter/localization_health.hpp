// 定位健康状态机 + 漂移检测（A07）。
//
// 为什么单独一层：small_gicp 收敛、残差低，并不代表位姿对。
// 场地里存在大片对称结构（平台边缘、柱子阵列），错误配准同样能收敛，
// 表现是"定位慢慢漂"或"某一帧突然跳到对面平台"。这类故障如果直接
// 发给下位机，车会朝错误方向走；如果处理成"直接 LOST 停机"，
// 又会因为偶发一两帧坏数据把整个任务打断。
//
// 所以这里做两件事：
//   1. **单帧跳变拒绝**：与上一次可信位姿比，超阈值就丢弃这一帧，
//      并且**不更新**上一次可信位姿（否则会被错误数据带着走）。
//   2. **滞回状态机**：好帧要连续 N 帧才回到 TRACKING，坏帧要连续 M 帧
//      才降级、K 帧才判 LOST。避免状态抖动。
//
// 硬约束：任何"恢复"都必须基于**新的可信观测**，不允许用"超时"把 LOST 拉回 TRACKING。
#ifndef POINT_LIO_ADAPTER__LOCALIZATION_HEALTH_HPP_
#define POINT_LIO_ADAPTER__LOCALIZATION_HEALTH_HPP_

#include <cstdint>
#include <string>

#include <Eigen/Geometry>

namespace nvwa
{
namespace localization
{

enum class HealthState : std::uint8_t
{
  UNINITIALIZED = 0,   ///< 还没拿到任何可信定位
  ODOM_ONLY = 1,       ///< 只有里程计（纯里程计模式）
  GLOBAL_TRACKING = 2, ///< 全局定位正常
  DEGRADED = 3,        ///< 全局定位可疑（跳变/陈旧/未收敛）
  LOST = 4,            ///< 全局定位失效
};

const char * toString(HealthState state);

struct HealthPolicy
{
  /// 单帧平移跳变阈值（米）。超过即视为错误配准，丢弃该帧。
  double max_position_jump_m = 0.6;
  /// 单帧偏航跳变阈值（度）。
  double max_yaw_jump_deg = 30.0;
  /// 连续多少个好帧才允许回到 GLOBAL_TRACKING（滞回，防抖）。
  int good_frames_to_track = 3;
  /// 连续多少个坏帧降级为 DEGRADED。
  int bad_frames_to_degrade = 2;
  /// 连续多少个坏帧判定 LOST。
  int bad_frames_to_lost = 10;
  /// 里程计超时（秒）：超过即视为里程计失效。
  double odom_timeout_s = 0.3;
  /// 全局位姿超时（秒）。
  double global_timeout_s = 0.5;
};

/// 健康状态机。所有输入都是"事实"，判定全部集中在这里。
class LocalizationHealthMonitor
{
public:
  struct Diagnostic
  {
    HealthState state = HealthState::UNINITIALIZED;
    const char * reason = "NO_DATA";
    int consecutive_good = 0;
    int consecutive_bad = 0;
    /// 累计丢弃的跳变帧数（诊断用）
    std::uint64_t rejected_jumps = 0;
    /// 最近一帧的输入有效性（供诊断）
    bool odom_valid = false;
    bool global_valid = false;
    /// 最近一帧的跳变量（便于定位"为什么被拒"）
    double last_jump_m = 0.0;
    double last_yaw_jump_deg = 0.0;
    bool has_trusted_pose = false;
  };

  LocalizationHealthMonitor() = default;
  explicit LocalizationHealthMonitor(const HealthPolicy & policy) : policy_(policy) {}

  /// 里程计观测。valid=false 表示没有输出或时间戳不可用。
  void observeOdom(bool valid, double stamp_s);

  /// 全局位姿观测。
  /// @param converged GICP 是否收敛
  /// @param stamp_s   观测时间戳
  /// @return true 表示本帧被接受（可作为可信位姿）
  bool observeGlobalPose(
    const Eigen::Isometry3d & pose, bool converged, double stamp_s);

  /// 进入故障态（急停、串口异常等）。
  void raiseFault(const char * reason);

  /// 清除故障：**必须**由新的可信观测驱动，不允许无条件恢复。
  void clearFault();

  const Diagnostic & diagnostic() const {return diagnostic_;}

  HealthState state() const {return diagnostic_.state;}

  const HealthPolicy & policy() const {return policy_;}

  /// 重新开始（任务重启）。
  void reset();

  /// 带策略重置：节点启动/改参数后调用。
  void reset(const HealthPolicy & policy);

private:
  void recompute();

  HealthPolicy policy_{};
  Diagnostic diagnostic_{};

  bool has_trusted_ = false;
  bool odom_seen_ = false;
  Eigen::Isometry3d trusted_pose_ = Eigen::Isometry3d::Identity();
  double last_odom_stamp_s_ = 0.0;
  double last_global_stamp_s_ = 0.0;
  bool faulted_ = false;
  std::string fault_reason_;
};

}  // namespace localization
}  // namespace nvwa

#endif  // POINT_LIO_ADAPTER__LOCALIZATION_HEALTH_HPP_

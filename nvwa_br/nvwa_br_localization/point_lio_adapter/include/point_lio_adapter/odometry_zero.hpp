// Point-LIO 开机归零（A02）。
//
// 目标：把"开机时车在哪"变成原点，输出
//   T_zero_base(t) = T_odom_base(t0)^{-1} · T_odom_base(t)
//
// 为什么不能"等 20 帧就归零"：
//   开机时机器人可能还在被人推、在自转、或者 Point-LIO 正在收敛（前几秒位姿会跳）。
//   用这种时刻的位姿当 t0，等于把误差烧进整个比赛过程，而且事后无法区分
//   "漂移"和"一开始就错了"。所以必须先确认**静止**，且位姿连续、时间戳连续。
//
// 诚实性要求：未冻结时 zero 位姿是 **UNKNOWN**（`frozen()==false`），
// 调用方必须按 UNKNOWN 处理，不许拿单位矩阵顶上。
#ifndef POINT_LIO_ADAPTER__ODOMETRY_ZERO_HPP_
#define POINT_LIO_ADAPTER__ODOMETRY_ZERO_HPP_

#include <cstddef>
#include <cstdint>

#include <Eigen/Geometry>

namespace nvwa
{
namespace localization
{

/// 静止判定 + 归零变换。
///
/// 刻意做成"喂样本 -> 自己判断"的拉模式（不是定时器回调），
/// 这样离线回放 rosbag 时可以直接按时间戳喂，逻辑与在线完全一致。
class OdometryZero
{
public:
  struct Options
  {
    /// 需要连续多少个静止样本才允许冻结。
    std::size_t min_static_samples = 20;
    /// 线速度阈值（m/s）：低于它算静止。
    double static_linear_eps = 0.01;
    /// 角速度阈值（rad/s）。
    double static_angular_eps = 0.02;
    /// 位姿间隔超过它就认为数据断流，静止计数清零（防止"中间断了几秒还连着算"）。
    double max_sample_gap_s = 0.5;
    /// 冻结后位姿过期时间：超过就报 stale。
    double max_pose_age_s = 0.5;
  };

  struct Status
  {
    bool frozen = false;             ///< 是否已完成归零
    std::size_t static_samples = 0;  ///< 当前连续静止样本数
    bool static_confirmed = false;   ///< 是否已满足静止条件（即使还没冻结）
    double last_stamp_s = 0.0;
    /// 冻结时用掉的位姿（便于日志复现）
    bool has_freeze_pose = false;
    Eigen::Isometry3d freeze_pose = Eigen::Isometry3d::Identity();
    /// 因为数据断流而重置静止计数的次数（诊断用）
    std::uint64_t gap_resets = 0;
    /// 因为运动而重置静止计数的次数
    std::uint64_t motion_resets = 0;
  };

  OdometryZero() = default;
  explicit OdometryZero(const Options & options) : options_(options) {}

  /// 喂一帧原始里程计（odom 系下身位姿 + 六维速度，顺序 [vx vy vz wx wy wz]）。
  /// 返回 true 表示本帧满足了静止条件（可能在本帧完成冻结）。
  bool observe(
    const Eigen::Isometry3d & T_odom_base,
    const Eigen::Matrix<double, 6, 1> & twist,
    double stamp_s);

  /// 归零变换：T_zero_base = T_odom_base(t0)^{-1} · T_odom_base。
  /// 未冻结或数据过期时返回 false，且**不修改** out（调用方必须保持 UNKNOWN）。
  bool apply(
    const Eigen::Isometry3d & T_odom_base,
    double stamp_s,
    Eigen::Isometry3d * out) const;

  bool frozen() const {return status_.frozen;}

  const Status & status() const {return status_;}

  const Options & options() const {return options_;}

  /// 重新开始归零（例如任务重启、机器人被搬动）。
  void reset();

  /// 带参数重置：节点运行时改参数后调用。
  void reset(const Options & options);

private:
  Options options_{};
  Status status_{};

  /// 冻结时记录的 T_odom_base(t0)
  Eigen::Isometry3d T_odom_base_at_freeze_ = Eigen::Isometry3d::Identity();
  bool has_previous_ = false;
  double previous_stamp_s_ = 0.0;
};

}  // namespace localization
}  // namespace nvwa

#endif  // POINT_LIO_ADAPTER__ODOMETRY_ZERO_HPP_

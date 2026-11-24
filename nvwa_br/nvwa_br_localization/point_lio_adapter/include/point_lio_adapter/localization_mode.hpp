// 两种定位运行模式（A03）。
//
// 任务书的核心要求：**实测速度**与**期望控制速度**是两种不同的数据，
// 不许用同一个字段混着表示。
//
//   odom_only   ：只提供"我在哪"，绝不提供底盘速度指令（底盘由 STM32 自己闭环）
//   prior_gicp  ：全局位姿可信时，才额外提供有效的 vx/vy/wz 期望速度
//
// 最关键的一条安全规则：**prior_gicp 失效时禁止自动降级成 odom_only 的运动控制**。
// 降级会让下位机以为还是同一个坐标系，实际 map 已经不可信 —— 车会朝着
// 错误的方向走。正确行为是：速度指令置为无效（`velocity_cmd_valid=false`），
// 由上位机安全取消导航任务。
#ifndef POINT_LIO_ADAPTER__LOCALIZATION_MODE_HPP_
#define POINT_LIO_ADAPTER__LOCALIZATION_MODE_HPP_

#include <cstdint>

#include <Eigen/Geometry>

namespace nvwa
{
namespace localization
{

enum class LocalizationMode : std::uint8_t
{
  ODOM_ONLY = 0,           ///< 纯里程计：只给位置，不给速度
  GLOBAL_RELOCALIZATION = 1,  ///< 重定位导航：位置 + 速度都可给
};

const char * toString(LocalizationMode mode);

/// 健康输入的原始事实（全部由调用方从各自话题取，不在这里猜）。
struct HealthInput
{
  /// 里程计是否有效（Point-LIO 有输出、时间戳新鲜、TF 可查）
  bool odom_valid = false;
  /// 全局位姿是否有效（small_gicp 收敛且通过合理性检查）
  bool global_pose_valid = false;
  /// 距最近一次成功全局配准的时间
  double global_pose_age_s = 1e9;
  /// 全局位姿允许的最大过期时间，超过即视为失效
  double max_global_pose_age_s = 0.5;
  /// Nav2 当前是否在主动输出速度
  bool navigation_active = false;
  /// Nav2 的速度指令是否新鲜（不是上一轮遗留的）
  bool velocity_cmd_fresh = false;
  /// 是否处于故障态（故障时一律不给速度）
  bool fault = false;
};

/// 对外输出的完整定位状态。
struct LocalizationOutput
{
  LocalizationMode mode = LocalizationMode::ODOM_ONLY;
  /// map 系（重定位）或 zero 系（纯里程计）下的位姿
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  /// 位姿是否可用。false 表示 UNKNOWN，下游禁止当已知用。
  bool pose_valid = false;

  /// 期望速度（仅当 velocity_cmd_valid 为 true 时才有意义）
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  /// 期望速度是否有效。**与 pose_valid 是两件事**。
  bool velocity_cmd_valid = false;

  /// 视觉/定位观测序号，用于下位机去重
  std::uint32_t observation_sequence = 0;
  /// 观测年龄（毫秒），下位机据此判断是否过期
  std::uint32_t observation_age_ms = 0;

  /// 为什么不可用（人类可读，进诊断）
  const char * reason = "";
};

/// 期望速度的原始指令（来自 Nav2 的 Twist）
struct VelocityCommand
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  bool fresh = false;
};

/// 纯函数：按模式与健康状态产出最终输出。所有安全规则集中在这里。
///
/// 规则表：
///   | 条件                                   | pose_valid | velocity_cmd_valid |
///   |----------------------------------------|------------|--------------------|
///   | odom_only                              | odom_valid | **false**（永远）  |
///   | prior_gicp + 全局失效                  | false      | false              |
///   | prior_gicp + 全局有效 + 导航未激活      | true       | false              |
///   | prior_gicp + 全局有效 + 导航激活 + 新鲜 | true       | true               |
///   | 任意 + fault                           | false      | false              |
LocalizationOutput makeLocalizationOutput(
  LocalizationMode mode,
  const Eigen::Isometry3d & pose,
  const HealthInput & health,
  const VelocityCommand & cmd,
  std::uint32_t observation_sequence);

}  // namespace localization
}  // namespace nvwa

#endif  // POINT_LIO_ADAPTER__LOCALIZATION_MODE_HPP_

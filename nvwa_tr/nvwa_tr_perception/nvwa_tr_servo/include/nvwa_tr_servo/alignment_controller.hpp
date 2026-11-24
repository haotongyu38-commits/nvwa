// 双闭环对准控制律（纯计算，无 ROS 依赖）。
//
// 从 `servo_node.cpp` 里抽出来的原因
// --------------------------------
// 原来的 `run_control()` 把"取哪一帧、算误差、跑 PID、判是否对齐、发消息"全揉在
// 一起，结果是任何一个判据都没法单测：要验"距离无效时不得宣布完成"，就得起一个
// rclcpp 节点、喂话题、再读消息。抽出来以后同一条判据是一个纯函数调用。
//
// 三个状态**分开表达**，不许合并
// ------------------------------
//   * `horizontal_aligned`：视线角在死区内
//   * `distance_aligned`  ：距离在死区内**且距离确实已知**
//   * `joint_aligned`     ：上面两个同时成立，且**连续**满足 `joint_confirm_frames` 帧
//
// 距离未知时 `distance_aligned` 恒为 false → `joint_aligned` 恒为 false →
// 永远到不了 `kAligned`。改动前的写法是 `range_aligned = !range_valid || ...`，
// 即"看不见距离就当它已经到位"，本模块明确禁止。
//
// 仅转向（distance loop 关闭）是一种**显式模式**：能追水平，但状态只报
// `kHorizontalOnly`，不报完成。
#pragma once

#include <limits>
#include <string>

#include "nvwa_tr_servo/pid.hpp"
#include "nvwa_tr_servo/servo_config.hpp"
#include "nvwa_tr_servo/servo_state.hpp"

namespace nvwa::servo
{
struct AlignmentInput
{
  std::string target_id{"logo"};
  double horizontal_px = 0.0;
  double horizontal_angle_rad = 0.0;
  double distance_m = std::numeric_limits<double>::quiet_NaN();
  bool measurement_valid = false;
  double dt_s = 0.0;
};

struct AlignmentOutput
{
  double vx_mps = 0.0;
  double wz_radps = 0.0;
  bool engaged = false;

  bool horizontal_aligned = false;
  bool distance_aligned = false;
  bool joint_aligned = false;

  ServoState state = ServoState::kIdle;
  std::string reason;
  bool reset = false;
};

class AlignmentController
{
public:
  explicit AlignmentController(const ServoConfig & config);

  void apply_config(const ServoConfig & config);

  bool set_target_distance(double target_m);
  double target_distance_m() const { return target_distance_m_; }

  void reset();

  AlignmentOutput update(const AlignmentInput & input, const ServoConfig & config);

  bool range_loop_active(const ServoConfig & config) const;

private:
  Pid yaw_pid_;
  Pid range_pid_;
  double target_distance_m_ = 0.0;
  std::string target_id_;
  int joint_streak_ = 0;
  bool had_measurement_ = false;
};
}  // namespace nvwa::servo

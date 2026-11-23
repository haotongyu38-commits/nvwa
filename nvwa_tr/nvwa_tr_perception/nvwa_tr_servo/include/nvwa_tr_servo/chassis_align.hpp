// 四舵轮对位阶段控制器（M7）：粗旋转 -> 平移接近 -> 精确对位 -> 完成。
//
// 输出 (vx, vy, wz) 交给 nvwa_br_navigation/nvwa_velocity_arbiter 统一仲裁（本模块不直接写 cmd_vel）。
// 四舵轮是否支持可靠横移由 `supports_omni` 决定：false 时 vy 恒为 0，用"旋转+前进"
// 策略（这是清单明确允许的降级）。
//
// 安全语义（全部 -> 零速 + reason）：
// * 目标丢失（target_valid=false）；
// * 障碍物进入停止距离（obstacle_distance_m < stop_distance_m）；
// * 动作超时（连续运行超过 timeout_s）。
// 这些都由本模块每帧闭环判，不依赖调用方"记得停车"。
#pragma once

#include <limits>
#include <string>

namespace nvwa::servo
{
enum class AlignPhase : int
{
  kIdle = 0,
  kRotate = 1,
  kTranslate = 2,
  kFine = 3,
  kDone = 4,
};

const char * to_string(AlignPhase phase);

struct AlignConfig
{
  bool supports_omni = false;
  double max_vx_mps = 0.30;
  double max_vy_mps = 0.15;
  double max_wz_radps = 0.40;
  double rotate_deadband_rad = 0.10;
  double translate_deadband_m = 0.03;
  double fine_deadband_m = 0.005;
  double stop_distance_m = 0.15;
  double timeout_s = 10.0;
  double yaw_gain = 1.0;
  double translate_gain = 1.0;
};

struct AlignInput
{
  double dx_m = 0.0;
  double dy_m = 0.0;
  double dyaw_rad = 0.0;
  bool target_valid = false;
  double obstacle_distance_m = std::numeric_limits<double>::infinity();
  double stamp_s = 0.0;
};

struct AlignOutput
{
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double wz_radps = 0.0;
  AlignPhase phase = AlignPhase::kIdle;
  bool done = false;
  std::string reason;
};

class ChassisAlignController
{
public:
  explicit ChassisAlignController(const AlignConfig & config = AlignConfig{});

  AlignOutput update(const AlignInput & input, double now_s);

  void reset();

  const AlignConfig & config() const { return config_; }

private:
  AlignConfig config_;
  AlignPhase phase_ = AlignPhase::kIdle;
  double start_s_ = 0.0;
};
}  // namespace nvwa::servo

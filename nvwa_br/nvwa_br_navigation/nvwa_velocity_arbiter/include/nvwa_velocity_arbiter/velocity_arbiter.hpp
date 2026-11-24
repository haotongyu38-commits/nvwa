// 底盘速度仲裁器（M7）：唯一的速度出口。
//
// 为什么必须有且只有这一个
// -------------------------
// Nav2、Logo 伺服、遥控、急停都在发"我要怎么动"。若每个源各自写 cmd_vel，谁后写谁赢，
// 会出现"导航还在直行、对位突然横移"这种抢方向盘事故。仲裁器把四个源按优先级收敛成
// 一条最终速度，视觉节点**不绕开它直接抢控制权**。
//
// 优先级（高 -> 低）：ESTOP > REMOTE(遥控) > ALIGN(对位) > NAV(导航)。
// 任何一条更高优先级的有效请求会**压制**更低优先级的请求。
//
// 失效语义：急停 / 请求过期（超时未更新）/ 无有效请求 -> 输出零速（engaged=false），
// 绝不沿用上一条速度。
#pragma once

#include <limits>
#include <map>
#include <string>

namespace nvwa::navigation
{
enum class VelocityPriority : int
{
  kEstop = 0,
  kRemote = 1,
  kAlign = 2,
  kNav = 3,
};

struct VelocityRequest
{
  VelocityPriority priority = VelocityPriority::kNav;
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double wz_radps = 0.0;
  double stamp_s = 0.0;
  std::string source;
  // 诊断字段：不参与仲裁，只用于日志与事件 detail（便于复盘"当时偏多少度、多远"）。
  // 默认 NaN 而不是 0：0 会被误读成"对得很准"。
  double yaw_err_rad = std::numeric_limits<double>::quiet_NaN();
  double range_m = std::numeric_limits<double>::quiet_NaN();
};

struct VelocityOutput
{
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double wz_radps = 0.0;
  bool engaged = false;
  std::string active_source;
};

// 视觉伺服侧的"请求"长什么样。
//
// 为什么不在 servo 节点里直接发 Twist（R7 的旧做法，本次整改）
// ----------------------------------------------------------
// 视觉节点自己发 cmd_vel，会与 Nav2 / 遥控 / 急停抢方向盘：谁后写谁赢。
// 现在视觉只发 ServoVelocity（请求），由本函数翻译成仲裁请求，仲裁器统一决定放行。
struct AlignCommand
{
  bool engaged = false;
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double wz_radps = 0.0;
  double yaw_err_rad = 0.0;
  double range_m = 0.0;
  double stamp_s = 0.0;
  std::string source = "align";
};

class VelocityArbiter
{
public:
  VelocityArbiter() = default;

  void request(const VelocityRequest & request, double now_s);

  void set_estop(bool estop);

  bool estop() const { return estop_; }

  VelocityOutput resolve(double now_s) const;

  double request_timeout_s = 0.5;

private:
  bool estop_ = false;
  std::map<int, VelocityRequest> requests_;  // priority -> 最新请求
};
// 伺服请求 -> 仲裁请求。未 engaged 时给"零速 ALIGN 请求"：
// 零速不是"没意见"，而是明确要求对位层停下，避免仲裁器回落到 Nav2 的速度。
VelocityRequest make_align_request(const AlignCommand & command);

}  // namespace nvwa::navigation

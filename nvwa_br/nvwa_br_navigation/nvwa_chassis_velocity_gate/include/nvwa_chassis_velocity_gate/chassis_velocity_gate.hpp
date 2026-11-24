// 底盘速度安全闸门：把"能算出来的速度"和"允许发给底盘的速度"分开。
//
// 为什么需要它
// ------------
// 上游 `fake_vel_transform` 是**有状态**的：它把最后一条非零速度缓存在
// `latest_cmd_vel_` 里，在 `odom + local_plan` 同步回调中反复重发。零速到来时它
// 只是"这一帧发个零"，**并不清缓存**，所以下一条同步回调会把**历史的非零速度**
// 重新发一遍。
//
// 现场表现：车已经停了、导航已经取消了，底盘突然又走一下。
//
// 上游代码不能改（项目规则：上游当教科书，不改源码），所以从外面加一道闸门：
// 闸门的"放行权"来自**导航命令本身**（`cmd_vel_nav2_result`），而不是来自被变换后
// 的 `/cmd_vel`。只要导航命令是零/超时/取消，闸门就输出零，无论上游重放什么。
//
// 三个不变量
// ----------
// 1. **零速即闩锁**：导航命令为零 -> 输出零，直到导航发来**新的**非零命令。
// 2. **幅值守恒**：`fake_vel_transform` 只做绕 z 旋转，`hypot(vx, vy)` 必须守恒、
//    `wz` 必须等于 `nav_wz + 期望自转`。不满足说明拿到的是**另一条**命令的重放
//    （或者自转参数配错了），一律拒绝放行。
// 3. **失效即零**：急停 / 定位未达 TRACKING / 导航取消 / 命令超时 / 变换超时，
//    全部输出零，绝不沿用上一条速度。
#pragma once

#include <string>

namespace nvwa::navigation
{

// 与 nvwa_interfaces/msg/LocalizationHealth 的 state 字段一一对应。
// 这里用 int 而不是引入接口包的依赖：核心逻辑要能脱离 ROS 单独测。
enum class LocalizationState : int
{
  kUninitialized = 0,
  kOdomOnly = 1,
  kGlobalTracking = 2,
  kDegraded = 3,
  kLost = 4,
};

struct GateParams
{
  // 导航命令超时：Nav2 停发（取消、崩溃、链路断）后多久判定失联。
  double command_timeout_s = 0.3;
  // 变换超时：`fake_vel_transform` 停发后多久判定失联。
  double transform_timeout_s = 0.3;
  // 判定"零速"的阈值：|v| 与 |wz| 都小于它就算零。
  double zero_eps = 1e-6;
  // 幅值/角速度守恒的容差。
  double conservation_tol = 1e-3;
  // 期望的自转速度。必须与 fake_vel_transform 的 init_spin_speed 一致；
  // 不一致会被本闸门判为 WZ_MISMATCH 并拦下（这是有意为之：
  // 自转参数配错时宁可停，也不能让底盘默默转起来）。
  double expected_spin_radps = 0.0;
  // DEGRADED 是否放行。默认不放行——"定位退化但仍可动"需要现场明确开启。
  bool allow_degraded = false;
};

struct GateOutput
{
  double vx_mps = 0.0;
  double vy_mps = 0.0;
  double wz_radps = 0.0;
  bool allowed = false;
  std::string reason = "UNINITIALIZED";
};

class ChassisVelocityGate
{
public:
  ChassisVelocityGate() = default;

  void reset();
  void reset(const GateParams & params);

  // 导航命令（`cmd_vel_nav2_result`）：放行权的唯一来源。
  void onNavCommand(double vx, double vy, double wz, double stamp_s);
  // 变换后的底盘命令（`/cmd_vel`）：只提供"数值长什么样"，不提供放行权。
  void onTransformedCommand(double vx, double vy, double wz, double stamp_s);
  // 导航取消确认（异步取消 ack 之后才发；见 AGENTS.md 的中断语义）。
  //
  // **电平语义**：true = 已取消（闩锁），false = 明确恢复。
  // 为什么不"靠新的非零命令自动解除"：取消之后 Nav2 的在途命令还会继续到几帧，
  // 一看到非零就解锁，等于取消没生效（第一版就是这么错的，真实图上一测就露）。
  // 恢复必须由任务层显式发 false——它才知道"新目标已经受理"。
  void onNavCanceled(bool canceled, double stamp_s);
  // 定位健康状态。
  void onLocalizationState(int state, double stamp_s);
  void setEstop(bool estop);

  bool estop() const { return estop_; }
  bool nav_canceled() const { return nav_canceled_; }

  GateOutput resolve(double now_s) const;

  // 给日志用的一句话描述（不参与判定）。
  std::string describe() const;

  const GateParams & params() const { return params_; }

private:
  bool isZero(double vx, double vy, double wz) const;

  GateParams params_{};

  bool estop_ = false;
  bool nav_canceled_ = false;
  double cancel_stamp_s_ = 0.0;

  bool has_nav_ = false;
  double nav_vx_ = 0.0;
  double nav_vy_ = 0.0;
  double nav_wz_ = 0.0;
  double nav_stamp_s_ = 0.0;

  bool has_transformed_ = false;
  double transformed_vx_ = 0.0;
  double transformed_vy_ = 0.0;
  double transformed_wz_ = 0.0;
  double transformed_stamp_s_ = 0.0;

  bool has_localization_ = false;
  LocalizationState localization_state_ = LocalizationState::kUninitialized;
  double localization_stamp_s_ = 0.0;
};

const char * localizationStateName(LocalizationState state);

}  // namespace nvwa::navigation

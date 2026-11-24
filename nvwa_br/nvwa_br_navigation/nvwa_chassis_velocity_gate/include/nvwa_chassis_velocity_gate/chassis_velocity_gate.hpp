// 底盘速度安全闸门：把"能算出来的速度"和"允许发给底盘的速度"分开。
//
// 为什么需要它
// ------------
// 上游 `fake_vel_transform` 是**有状态**的：它把最后一条非零速度缓存在
// `latest_cmd_vel_` 里，在 `odom + local_plan` 同步回调中反复重发。零速到来时它
// 只是"这一帧发个零"，**并不清缓存**，所以下一条同步回调会把**历史的非零速度**
// 重新发一遍。现场表现：车已经停了、导航已经取消了，底盘突然又走一下。
//
// 上游代码不能改（项目规则：上游当教科书，不改源码），所以从外面加一道闸门：
// 闸门的"放行权"来自**导航命令本身**（`cmd_vel_nav2_result`），而不是来自被变换后
// 的 `/cmd_vel`。只要导航命令是零/超时/取消，闸门就输出零，无论上游重放什么。
//
// 不变量
// ------
// 1. **零速即闩锁**：导航命令为零 -> 输出零，直到导航发来**新的**非零命令。
// 2. **幅值守恒**：`fake_vel_transform` 只做绕 z 旋转，`hypot(vx, vy)` 必须守恒、
//    `wz` 必须等于 `nav_wz + 期望自转`。
// 3. **旋转连续性**：幅值相同**不代表**同一条指令——`(1,0)` 与 `(0,1)` 模长都是 1，
//    运动方向却差 90°。所以还要看"变换结果相对导航命令的旋转偏移"：底盘世界朝向
//    物理连续，偏移不可能逐帧跳变。偏移跳变 = 拿到的是**另一条**命令的重放。
// 4. **失效即零**：急停 / 定位未达 TRACKING / **定位健康状态过期** / 导航取消 /
//    命令超时 / 变换超时 / 时间戳非法 / 非有限数，全部输出零，绝不沿用上一条速度。
// 5. **故障后重授权**：任何故障解除后，必须在**故障解除之后**收到新的导航命令才
//    放行；绝不拿故障发生前那条命令直接继续走。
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
  // 定位健康状态超时。
  //
  // 为什么必须有：定位节点崩溃后，最后一条 `GLOBAL_TRACKING` 会一直留在闸门里，
  // 于是 Nav2 发多少就放多少——车在"以为自己知道在哪"的状态下继续跑。
  // 健康状态是**有寿命的观测**，不是一次性开关。
  double localization_timeout_s = 0.3;
  // 时间戳宽容度：比 now + 该值更超前的时间戳视为非法（时钟跳变 / 伪造）。
  double max_future_skew_s = 0.05;
  // 判定"零速"的阈值：|v| 与 |wz| 都小于它就算零。
  double zero_eps = 1e-6;
  // 幅值/角速度守恒的容差。
  double conservation_tol = 1e-3;
  // 帧间"旋转偏移"跳变上限（rad）。
  //
  // 变换结果相对导航命令的旋转偏移 = 底盘世界朝向，物理上连续。
  // 20 Hz 下即使以 3 rad/s 满速自转，一帧也才 0.15 rad；偏移一帧跳 0.8 rad
  // 只可能是拿到了另一条命令的变换结果。
  double max_yaw_offset_jump_rad = 0.8;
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

  // 非 const：闸门**有状态**（要记录故障边沿与重授权时刻）。
  GateOutput resolve(double now_s);

  // 给日志用的一句话描述（不参与判定）。
  std::string describe() const;

  const GateParams & params() const { return params_; }

private:
  bool isZero(double vx, double vy, double wz) const;
  bool localizationAllows() const;
  // 时间戳是否可信：有限，且不显著超前于 now。
  bool stampTrusted(double stamp_s, double now_s) const;
  static bool allFinite(double a, double b, double c);
  // 控制权切换/故障时清空历史指令：不允许旧指令在恢复后被复用。
  void clearHistory();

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

  // 旋转偏移连续性（幅值守恒的补充）
  bool has_yaw_offset_ = false;
  double last_yaw_offset_rad_ = 0.0;
  bool offset_inconsistent_ = false;

  // 故障边沿与重授权
  bool fault_active_ = false;
  double rearm_stamp_s_ = 0.0;
};

const char * localizationStateName(LocalizationState state);

}  // namespace nvwa::navigation

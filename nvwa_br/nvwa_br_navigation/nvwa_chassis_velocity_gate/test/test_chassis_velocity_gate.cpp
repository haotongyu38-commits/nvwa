// 底盘速度安全闸门测试。
//
// 覆盖的安全回归：
// 1. 自转速度为 0 时，放行的 wz 必须等于导航命令的 wz（不允许被额外叠加自转）；
// 2. 非零 -> 零速 之后，上游重放的历史非零速度**不得**重新发到底盘；
// 3. 导航取消 / 定位失效 / 命令超时 / 变换超时 的零速保护；
// 5. 无先验点云（UNINITIALIZED）不得当成重定位成功放行。
#include <gtest/gtest.h>

#include <cmath>

#include "nvwa_chassis_velocity_gate/chassis_velocity_gate.hpp"

namespace
{
using nvwa::navigation::ChassisVelocityGate;
using nvwa::navigation::GateOutput;
using nvwa::navigation::GateParams;

constexpr int kTracking = static_cast<int>(nvwa::navigation::LocalizationState::kGlobalTracking);
constexpr int kUninitialized =
  static_cast<int>(nvwa::navigation::LocalizationState::kUninitialized);
constexpr int kOdomOnly = static_cast<int>(nvwa::navigation::LocalizationState::kOdomOnly);
constexpr int kDegraded = static_cast<int>(nvwa::navigation::LocalizationState::kDegraded);
constexpr int kLost = static_cast<int>(nvwa::navigation::LocalizationState::kLost);

// 一个"一切正常"的闸门：定位 TRACKING、导航与变换都是最新的一帧。
ChassisVelocityGate healthy(double vx = 0.5, double vy = 0.1, double wz = 0.2)
{
  ChassisVelocityGate gate;
  gate.onLocalizationState(kTracking, 0.0);
  gate.onNavCommand(vx, vy, wz, 1.0);
  gate.onTransformedCommand(vx, vy, wz, 1.0);
  return gate;
}

void expectZero(const GateOutput & output)
{
  EXPECT_FALSE(output.allowed);
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(output.vy_mps, 0.0);
  EXPECT_DOUBLE_EQ(output.wz_radps, 0.0);
}

// ---- 正常放行 ----

TEST(ChassisVelocityGate, PassesFreshCommandWhenHealthy)
{
  auto gate = healthy(0.5, 0.1, 0.2);
  const GateOutput output = gate.resolve(1.1);
  EXPECT_TRUE(output.allowed);
  EXPECT_EQ(output.reason, "PASS");
  // 数值必须来自变换结果（带帧修正），不是直接抄导航命令。
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.5);
  EXPECT_DOUBLE_EQ(output.vy_mps, 0.1);
  EXPECT_DOUBLE_EQ(output.wz_radps, 0.2);
}

TEST(ChassisVelocityGate, UsesTransformedValuesNotRawNavCommand)
{
  ChassisVelocityGate gate;
  gate.onLocalizationState(kTracking, 0.0);
  // 导航命令朝向 (1,0)，车体转了 90° 后变换结果是 (0,1)。
  gate.onNavCommand(1.0, 0.0, 0.0, 1.0);
  gate.onTransformedCommand(0.0, 1.0, 0.0, 1.0);
  const GateOutput output = gate.resolve(1.1);
  EXPECT_TRUE(output.allowed) << output.reason;
  EXPECT_NEAR(output.vx_mps, 0.0, 1e-12);
  EXPECT_NEAR(output.vy_mps, 1.0, 1e-12);
}

// ---- 安全回归 1：自转速度为 0 ----

TEST(ChassisVelocityGate, ZeroSpinKeepsAngularVelocityUnchanged)
{
  // expected_spin_radps 默认 0：放行的 wz 必须**等于**导航命令的 wz。
  auto gate = healthy(0.0, 0.0, 0.7);
  const GateOutput output = gate.resolve(1.1);
  ASSERT_TRUE(output.allowed) << output.reason;
  EXPECT_DOUBLE_EQ(output.wz_radps, 0.7)
    << "自转速度为 0 时底盘角速度必须与导航命令一致";
}

TEST(ChassisVelocityGate, NonZeroSpinIsRejectedAsMisconfiguration)
{
  // 若配置里 init_spin_speed 还是 3.14，变换结果会多出 3.14 rad/s。
  // 闸门必须拦下，而不是让底盘默默转起来。
  ChassisVelocityGate gate;
  gate.onLocalizationState(kTracking, 0.0);
  gate.onNavCommand(0.0, 0.0, 0.5, 1.0);
  gate.onTransformedCommand(0.0, 0.0, 0.5 + 3.14, 1.0);
  const GateOutput output = gate.resolve(1.1);
  expectZero(output);
  EXPECT_EQ(output.reason, "WZ_MISMATCH");
}

// ---- 安全回归 2：历史非零速度不得重放 ----

TEST(ChassisVelocityGate, ZeroCommandLatchesZero)
{
  auto gate = healthy(0.6, 0.0, 0.0);
  ASSERT_TRUE(gate.resolve(1.1).allowed);

  gate.onNavCommand(0.0, 0.0, 0.0, 2.0);
  gate.onTransformedCommand(0.0, 0.0, 0.0, 2.0);
  const GateOutput output = gate.resolve(2.1);
  expectZero(output);
  EXPECT_EQ(output.reason, "NAV_COMMAND_ZERO");
}

TEST(ChassisVelocityGate, StaleReplayAfterZeroIsRejected)
{
  // 现场事故复现：导航非零 -> 零速 -> 上游同步回调把**历史的非零速度**重放一次。
  // 上游 fake_vel_transform 的 latest_cmd_vel_ 缓存不清，就是这么重放的。
  ChassisVelocityGate gate;
  gate.onLocalizationState(kTracking, 0.0);
  gate.onNavCommand(0.8, 0.0, 0.0, 1.0);
  gate.onTransformedCommand(0.8, 0.0, 0.0, 1.0);
  ASSERT_TRUE(gate.resolve(1.1).allowed);

  // 零速：导航与变换都归零
  gate.onNavCommand(0.0, 0.0, 0.0, 2.0);
  gate.onTransformedCommand(0.0, 0.0, 0.0, 2.0);
  ASSERT_FALSE(gate.resolve(2.1).allowed);

  // 上游重放历史非零速度（变换结果又变成 0.8）
  gate.onTransformedCommand(0.8, 0.0, 0.0, 2.05);
  const GateOutput output = gate.resolve(2.1);
  expectZero(output);
  EXPECT_EQ(output.reason, "NAV_COMMAND_ZERO")
    << "导航命令为零时，任何历史非零速度都不许发到底盘";
}

TEST(ChassisVelocityGate, DifferentCommandReplayIsRejectedByConservation)
{
  // 更隐蔽的一种重放：导航已经换成另一条非零命令，上游却重放了**上一条**非零命令。
  // 两条命令的模不同 -> 幅值守恒被破坏 -> 拒绝。
  ChassisVelocityGate gate;
  gate.onLocalizationState(kTracking, 0.0);
  gate.onNavCommand(0.3, 0.0, 0.0, 1.0);
  gate.onTransformedCommand(0.3, 0.0, 0.0, 1.0);
  ASSERT_TRUE(gate.resolve(1.1).allowed);

  // 导航改成 0.9，但变换结果还是旧的 0.3（重放）
  gate.onNavCommand(0.9, 0.0, 0.0, 2.0);
  gate.onTransformedCommand(0.3, 0.0, 0.0, 2.0);
  const GateOutput output = gate.resolve(2.1);
  expectZero(output);
  EXPECT_EQ(output.reason, "TRANSFORM_MISMATCH");
}

TEST(ChassisVelocityGate, ZeroCommandDoesNotClearCancelLatch)
{
  ChassisVelocityGate gate;
  gate.onLocalizationState(kTracking, 0.0);
  gate.onNavCommand(0.5, 0.0, 0.0, 1.0);
  gate.onTransformedCommand(0.5, 0.0, 0.0, 1.0);
  gate.onNavCanceled(true, 2.0);

  // 取消之后又来一条**零速**命令：不能因此解除闩锁
  gate.onNavCommand(0.0, 0.0, 0.0, 3.0);
  gate.onTransformedCommand(0.0, 0.0, 0.0, 3.0);
  EXPECT_EQ(gate.resolve(3.1).reason, "NAV_CANCELED");

  // 取消之后 Nav2 的在途非零命令还在到：同样不许解除
  gate.onNavCommand(0.5, 0.0, 0.0, 3.2);
  gate.onTransformedCommand(0.5, 0.0, 0.0, 3.2);
  EXPECT_EQ(gate.resolve(3.3).reason, "NAV_CANCELED")
    << "在途命令不能解除取消闩锁";
}

// ---- 安全回归 3：取消 / 定位失效 / 超时 ----

TEST(ChassisVelocityGate, NavCanceledStopsUntilNewCommand)
{
  auto gate = healthy(0.5, 0.0, 0.0);
  gate.onNavCanceled(true, 2.0);
  expectZero(gate.resolve(2.1));
  EXPECT_EQ(gate.resolve(2.1).reason, "NAV_CANCELED");

  // 只有显式恢复（false）才解除闩锁
  gate.onNavCanceled(false, 3.0);
  gate.onNavCommand(0.5, 0.0, 0.0, 3.0);
  gate.onTransformedCommand(0.5, 0.0, 0.0, 3.0);
  EXPECT_TRUE(gate.resolve(3.1).allowed);
}

TEST(ChassisVelocityGate, NavCommandTimeoutStops)
{
  auto gate = healthy(0.5, 0.0, 0.0);
  // 命令停在 t=1.0，超时 0.3 s
  const GateOutput output = gate.resolve(1.5);
  expectZero(output);
  EXPECT_EQ(output.reason, "NAV_COMMAND_TIMEOUT");
}

TEST(ChassisVelocityGate, TransformTimeoutStops)
{
  ChassisVelocityGate gate;
  gate.onLocalizationState(kTracking, 0.0);
  gate.onNavCommand(0.5, 0.0, 0.0, 1.4);   // 导航是新的
  gate.onTransformedCommand(0.5, 0.0, 0.0, 1.0);  // 变换是旧的
  const GateOutput output = gate.resolve(1.5);
  expectZero(output);
  EXPECT_EQ(output.reason, "TRANSFORM_TIMEOUT");
}

TEST(ChassisVelocityGate, EstopOverridesEverything)
{
  auto gate = healthy(0.5, 0.0, 0.0);
  gate.setEstop(true);
  expectZero(gate.resolve(1.1));
  EXPECT_EQ(gate.resolve(1.1).reason, "ESTOP");

  gate.setEstop(false);
  EXPECT_TRUE(gate.resolve(1.1).allowed);
}

TEST(ChassisVelocityGate, LostLocalizationStops)
{
  auto gate = healthy(0.5, 0.0, 0.0);
  gate.onLocalizationState(kLost, 1.05);
  expectZero(gate.resolve(1.1));
  EXPECT_EQ(gate.resolve(1.1).reason, "LOCALIZATION_LOST");
}

TEST(ChassisVelocityGate, OdomOnlyStops)
{
  auto gate = healthy(0.5, 0.0, 0.0);
  gate.onLocalizationState(kOdomOnly, 1.05);
  EXPECT_EQ(gate.resolve(1.1).reason, "LOCALIZATION_ODOM_ONLY");
}

TEST(ChassisVelocityGate, DegradedStopsByDefault)
{
  auto gate = healthy(0.5, 0.0, 0.0);
  gate.onLocalizationState(kDegraded, 1.05);
  expectZero(gate.resolve(1.1));
  EXPECT_EQ(gate.resolve(1.1).reason, "LOCALIZATION_DEGRADED");
}

TEST(ChassisVelocityGate, DegradedPassesWhenExplicitlyAllowed)
{
  ChassisVelocityGate gate;
  GateParams params;
  params.allow_degraded = true;
  gate.reset(params);
  gate.onLocalizationState(kDegraded, 0.0);
  gate.onNavCommand(0.5, 0.0, 0.0, 1.0);
  gate.onTransformedCommand(0.5, 0.0, 0.0, 1.0);
  EXPECT_TRUE(gate.resolve(1.1).allowed);
}

TEST(ChassisVelocityGate, UnknownLocalizationStateIsTreatedAsLost)
{
  auto gate = healthy(0.5, 0.0, 0.0);
  gate.onLocalizationState(42, 1.05);  // 越界值
  expectZero(gate.resolve(1.1));
  EXPECT_EQ(gate.resolve(1.1).reason, "LOCALIZATION_LOST");
}

TEST(ChassisVelocityGate, MissingLocalizationStateStops)
{
  // 一帧健康状态都没收到过：不知道能不能动，按不可动处理。
  ChassisVelocityGate gate;
  gate.onNavCommand(0.5, 0.0, 0.0, 1.0);
  gate.onTransformedCommand(0.5, 0.0, 0.0, 1.0);
  expectZero(gate.resolve(1.1));
  EXPECT_EQ(gate.resolve(1.1).reason, "LOCALIZATION_UNKNOWN");
}

// ---- 安全回归 5：无先验点云不得当成重定位成功 ----

TEST(ChassisVelocityGate, NoPriorPcdIsNeverTreatedAsTracking)
{
  // 没有先验 PCD 时，small_gicp 只发一帧初始 map->odom，健康状态是 UNINITIALIZED。
  // 这时候"有 TF、有速度命令"看起来一切正常，但定位其实没成立——必须停车。
  auto gate = healthy(0.5, 0.0, 0.0);
  gate.onLocalizationState(kUninitialized, 1.05);
  const GateOutput output = gate.resolve(1.1);
  expectZero(output);
  EXPECT_EQ(output.reason, "LOCALIZATION_UNINITIALIZED");
  EXPECT_FALSE(output.allowed) << "初始 map->odom 不是重定位成功";
}

// ---- 复位语义 ----

TEST(ChassisVelocityGate, ResetClearsLatches)
{
  auto gate = healthy(0.5, 0.0, 0.0);
  gate.setEstop(true);
  gate.onNavCanceled(true, 2.0);
  gate.reset();
  // 复位后既没有急停也没有取消，但还没收到任何输入 -> 不可动
  expectZero(gate.resolve(3.0));
  EXPECT_EQ(gate.resolve(3.0).reason, "LOCALIZATION_UNKNOWN");
  EXPECT_FALSE(gate.estop());
  EXPECT_FALSE(gate.nav_canceled());
}

TEST(ChassisVelocityGate, DescribeReportsStateForDiagnostics)
{
  auto gate = healthy();
  gate.onNavCanceled(true, 2.0);
  const std::string text = gate.describe();
  EXPECT_NE(text.find("GLOBAL_TRACKING"), std::string::npos);
  EXPECT_NE(text.find("canceled=1"), std::string::npos);
}

}  // namespace

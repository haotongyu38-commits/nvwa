// 双闭环控制律：三态语义、失效不驱动、限幅与方向。
//
// 最要紧的一条回归测试是 `DistanceUnknownNeverCompletes`：
// 改动前 `servo_node` 的判据是 `range_aligned = !range_valid || |e|<=tol`，
// 即**距离算不出来的时候直接宣布对齐**。那条判据在"logo 尺寸没标定"时会让车
// 停在任意距离并报 ALIGNED，是最难在现场发现的一类错误。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "nvwa_tr_servo/alignment_controller.hpp"

namespace
{
using nvwa::servo::AlignmentController;
using nvwa::servo::AlignmentInput;
using nvwa::servo::AlignmentOutput;
using nvwa::servo::ServoConfig;
using nvwa::servo::ServoState;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kDegToRad = M_PI / 180.0;

ServoConfig make_config()
{
  ServoConfig config;
  // 纯 P：测试里不想要积分/微分带来的历史依赖
  config.pid_yaw.kp = 1.0;
  config.pid_yaw.ki = 0.0;
  config.pid_yaw.kd = 0.0;
  config.pid_range.kp = 1.0;
  config.pid_range.ki = 0.0;
  config.pid_range.kd = 0.0;
  config.yaw_deadband_deg = 0.5;
  config.max_wz_radps = 0.4;
  config.max_vx_mps = 0.15;
  config.target_range_m = 0.8;
  config.range_tolerance_m = 0.03;
  config.enable_range_loop = true;
  config.logo_metric_ready = true;
  config.invert_yaw = false;
  config.inhibit_forward_angle_deg = 10.0;
  config.approach_slowdown_m = 0.15;
  config.approach_max_vx_mps = 0.05;
  config.joint_confirm_frames = 3;
  return config;
}

AlignmentInput make_input(double angle_rad, double distance_m)
{
  AlignmentInput input;
  input.target_id = "logo";
  input.horizontal_angle_rad = angle_rad;
  input.distance_m = distance_m;
  input.measurement_valid = true;
  input.dt_s = 0.05;
  return input;
}
}  // namespace

// ---- 核心回归：距离未知时永远不算完成 ----

TEST(AlignmentControllerTest, DistanceUnknownNeverCompletes)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  // 水平完全对准，但距离是 NaN（PnP 没解出来 / 尺寸没标定）
  for (int i = 0; i < 10; ++i) {
    const AlignmentOutput out = controller.update(make_input(0.0, kNaN), config);
    EXPECT_TRUE(out.horizontal_aligned);
    EXPECT_FALSE(out.distance_aligned);
    EXPECT_FALSE(out.joint_aligned);
    EXPECT_EQ(out.state, ServoState::kHorizontalOnly);
    EXPECT_EQ(out.reason, "DISTANCE_UNKNOWN");
    EXPECT_FALSE(nvwa::servo::state_is_complete(out.state));
  }
}

TEST(AlignmentControllerTest, DisabledRangeLoopNeverCompletes)
{
  ServoConfig config = make_config();
  config.enable_range_loop = false;
  AlignmentController controller(config);

  // 距离恰好等于目标值，但距离环被关掉 → 只报 HORIZONTAL_ONLY
  for (int i = 0; i < 5; ++i) {
    const AlignmentOutput out = controller.update(make_input(0.0, 0.8), config);
    EXPECT_TRUE(out.horizontal_aligned);
    EXPECT_FALSE(out.distance_aligned);
    EXPECT_FALSE(out.joint_aligned);
    EXPECT_EQ(out.state, ServoState::kHorizontalOnly);
    EXPECT_EQ(out.reason, "RANGE_LOOP_DISABLED");
  }
}

// 关键点米制尺寸没标定 → 距离不可信 → 同样不许完成
TEST(AlignmentControllerTest, MetricNotReadyNeverCompletes)
{
  ServoConfig config = make_config();
  config.logo_metric_ready = false;
  AlignmentController controller(config);

  for (int i = 0; i < 5; ++i) {
    const AlignmentOutput out = controller.update(make_input(0.0, 0.8), config);
    EXPECT_FALSE(out.joint_aligned);
    EXPECT_EQ(out.state, ServoState::kHorizontalOnly);
    EXPECT_EQ(out.reason, "METRIC_NOT_READY");
  }
}

// ---- 正常完成路径 ----

TEST(AlignmentControllerTest, CompletesAfterConfirmFrames)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  // joint_confirm_frames = 3
  const AlignmentOutput first = controller.update(make_input(0.0, 0.8), config);
  EXPECT_FALSE(first.joint_aligned);
  EXPECT_EQ(first.state, ServoState::kHorizontalOnly);

  const AlignmentOutput second = controller.update(make_input(0.0, 0.8), config);
  EXPECT_FALSE(second.joint_aligned);

  const AlignmentOutput third = controller.update(make_input(0.0, 0.8), config);
  EXPECT_TRUE(third.joint_aligned);
  EXPECT_EQ(third.state, ServoState::kAligned);
  EXPECT_TRUE(nvwa::servo::state_is_complete(third.state));
  // 完成态不发力
  EXPECT_DOUBLE_EQ(third.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(third.wz_radps, 0.0);
  EXPECT_TRUE(third.engaged);
}

// 中间掉出容差 → 连续计数归零，必须重新累计
TEST(AlignmentControllerTest, StreakBreaksWhenConditionFails)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  controller.update(make_input(0.0, 0.8), config);
  controller.update(make_input(0.0, 0.8), config);
  // 一帧距离掉出死区
  const AlignmentOutput broken = controller.update(make_input(0.0, 1.2), config);
  EXPECT_FALSE(broken.joint_aligned);
  // 再来一帧也不该完成（计数刚归零）
  const AlignmentOutput after = controller.update(make_input(0.0, 0.8), config);
  EXPECT_FALSE(after.joint_aligned);
}

// ---- 未完成时的行为 ----

TEST(AlignmentControllerTest, OffDistanceStaysHorizontalOnlyAndMoves)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  const AlignmentOutput out = controller.update(make_input(0.0, 1.0), config);  // 远 0.2 m
  EXPECT_TRUE(out.horizontal_aligned);
  EXPECT_FALSE(out.distance_aligned);
  EXPECT_EQ(out.state, ServoState::kHorizontalOnly);
  EXPECT_EQ(out.reason, "DISTANCE_OFFSET");
  EXPECT_GT(out.vx_mps, 0.0);  // 向前靠近
}

// 太近 → 倒退（vx < 0）
TEST(AlignmentControllerTest, TooCloseDrivesBackward)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  const AlignmentOutput out = controller.update(make_input(0.0, 0.5), config);  // 近 0.3 m
  EXPECT_LT(out.vx_mps, 0.0);
}

// 水平误差大时抑制前进（横着往前拱会让目标出画）
TEST(AlignmentControllerTest, LargeAngleInhibitsForwardMotion)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  const double angle = 20.0 * kDegToRad;  // > inhibit_forward_angle_deg(10)
  const AlignmentOutput out = controller.update(make_input(angle, 2.0), config);
  EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
  EXPECT_NE(0.0, out.wz_radps);
  EXPECT_EQ(out.state, ServoState::kTracking);
}

// 接近段限速
TEST(AlignmentControllerTest, ApproachSpeedIsLimited)
{
  ServoConfig config = make_config();
  config.pid_range.kp = 10.0;  // 故意做大增益，让未限速时会远超上限
  AlignmentController controller(config);

  const AlignmentOutput out = controller.update(make_input(0.0, 0.85), config);  // 差 0.05 m
  EXPECT_LE(std::fabs(out.vx_mps), config.approach_max_vx_mps + 1e-9);
  EXPECT_GT(out.vx_mps, 0.0);
}

TEST(AlignmentControllerTest, WzRespectsOutputLimit)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  const AlignmentOutput out = controller.update(make_input(1.0, 0.8), config);  // 1 rad
  EXPECT_LE(std::fabs(out.wz_radps), config.max_wz_radps + 1e-9);
  EXPECT_NEAR(std::fabs(out.wz_radps), config.max_wz_radps, 1e-9);
}

// ---- 方向与符号 ----

TEST(AlignmentControllerTest, TargetOnRightYieldsNegativeWz)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  const AlignmentOutput out = controller.update(make_input(0.2, kNaN), config);
  EXPECT_LT(out.wz_radps, 0.0) << "目标在右(+angle) -> 右转 -> ROS 的 +wz 逆时针 -> 应为负";
}

TEST(AlignmentControllerTest, InvertYawFlipsWzSign)
{
  ServoConfig config = make_config();
  config.invert_yaw = true;
  AlignmentController controller(config);

  const AlignmentOutput out = controller.update(make_input(0.2, kNaN), config);
  EXPECT_GT(out.wz_radps, 0.0);
}

// ---- 测量丢失 ----

TEST(AlignmentControllerTest, LostMeasurementDisengagesAndResets)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  controller.update(make_input(0.2, 1.0), config);

  AlignmentInput lost = make_input(0.0, kNaN);
  lost.measurement_valid = false;
  const AlignmentOutput out = controller.update(lost, config);

  EXPECT_FALSE(out.engaged);
  EXPECT_DOUBLE_EQ(out.vx_mps, 0.0);
  EXPECT_DOUBLE_EQ(out.wz_radps, 0.0);
  EXPECT_EQ(out.state, ServoState::kAcquiring);
  EXPECT_EQ(out.reason, "NO_MEASUREMENT");
  EXPECT_TRUE(out.reset) << "从有测量掉到无测量必须复位积分";
}

// 换目标 → 复位并打标记
TEST(AlignmentControllerTest, TargetSwitchResets)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  controller.update(make_input(0.2, 1.0), config);

  AlignmentInput switched = make_input(0.2, 1.0);
  switched.target_id = "logo_2";
  const AlignmentOutput out = controller.update(switched, config);
  EXPECT_TRUE(out.reset);
}

// ---- target_distance 运行时更新 ----

TEST(AlignmentControllerTest, SetTargetDistanceRejectsInvalidValues)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);
  EXPECT_DOUBLE_EQ(controller.target_distance_m(), 0.8);

  EXPECT_FALSE(controller.set_target_distance(kNaN));
  EXPECT_FALSE(controller.set_target_distance(0.0));
  EXPECT_FALSE(controller.set_target_distance(-1.0));
  EXPECT_FALSE(controller.set_target_distance(std::numeric_limits<double>::infinity()));
  // 非法值必须**不改动**现值，而不是悄悄夹成合法值
  EXPECT_DOUBLE_EQ(controller.target_distance_m(), 0.8);
}

TEST(AlignmentControllerTest, SetTargetDistanceUpdatesAndRestartsConfirmation)
{
  const ServoConfig config = make_config();
  AlignmentController controller(config);

  // 先在 0.8 m 上完成
  controller.update(make_input(0.0, 0.8), config);
  controller.update(make_input(0.0, 0.8), config);
  const AlignmentOutput done = controller.update(make_input(0.0, 0.8), config);
  ASSERT_TRUE(done.joint_aligned);

  // 目标改成 0.6 m：0.8 m 立刻不再算到位，且确认计数重新开始
  ASSERT_TRUE(controller.set_target_distance(0.6));
  EXPECT_DOUBLE_EQ(controller.target_distance_m(), 0.6);

  const AlignmentOutput after = controller.update(make_input(0.0, 0.8), config);
  EXPECT_FALSE(after.joint_aligned);
  EXPECT_EQ(after.reason, "DISTANCE_OFFSET");
  // 实测 0.8 m、目标 0.6 m → 误差 +0.2 m（太远）→ 应当**向前**靠近。
  // （我第一版把这里写成了后退，是把"距离变小"与"距离误差变小"搞混了。）
  EXPECT_GT(after.vx_mps, 0.0) << "实测 0.8 而目标 0.6 → 还太远 → 向前";
}

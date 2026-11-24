// RelativeTargetPose 消息级回归（R3.1.1）。
//
// 核心缺陷：倾角二义时 `rotation_valid=false`，但 `PoseTransformResult.rotation`
// 的默认值是**单位矩阵**，而节点会无条件把它拷进 `rotation_target`。
// 于是"姿态不可观测"最终变成一条看起来完全正常的"目标正对着我"的姿态。
// 默认值不是测量值，不许冒充。

#include "nvwa_tr_servo/relative_pose_message.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

namespace {
using nvwa::facts::CameraExtrinsic;
using nvwa::facts::kCameraOpticalFrame;
using nvwa::facts::kRobotBaseFrame;
using nvwa::facts::make_extrinsic;
using nvwa::facts::make_static_extrinsic;
using nvwa::facts::CameraExtrinsicConfig;
using nvwa::facts::Matrix3;
using nvwa::facts::Vec3;
using nvwa::servo::LogoPoseFact;
using nvwa::servo::make_lost_relative_pose;
using nvwa::servo::make_relative_pose_message;
using nvwa::servo::PoseTransformInput;
using nvwa::servo::PoseTransformPolicy;
using nvwa::servo::PoseTransformResult;
using nvwa::servo::transform_pose_to_base;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kTol = 1e-9;

const Matrix3 kIdentity{{
  {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};

CameraExtrinsic measured_mount()
{
  return make_static_extrinsic(Vec3{0.10, 0.0, 0.0}, 0.0, 0.0, 0.0, "calib.yaml");
}

CameraExtrinsic no_mount()
{
  return make_extrinsic(CameraExtrinsicConfig{});
}

// PnP 精测：位置可信，姿态可信
LogoPoseFact pnp_fact_with_rotation()
{
  LogoPoseFact fact;
  fact.valid = true;
  fact.bearing_only = false;
  fact.source_level = 0;
  fact.x_m = 0.0;
  fact.y_m = 0.0;
  fact.z_m = 1.0;
  fact.yaw_rad = 0.3;
  fact.yaw_valid = true;
  fact.rotation_valid = true;
  fact.rotation_camera_logo = kIdentity;
  fact.reprojection_error_px = 1.2;
  return fact;
}

// 倾角二义：平移可能可用，姿态不可信（fact 已把 rotation_valid 置 false）
LogoPoseFact ambiguous_fact()
{
  LogoPoseFact fact;
  fact.valid = true;
  fact.bearing_only = false;
  fact.source_level = 1;
  fact.x_m = 0.0;
  fact.y_m = 0.0;
  fact.z_m = 1.0;
  fact.yaw_rad = kNaN;
  fact.yaw_valid = false;
  fact.rotation_valid = false;
  fact.reason = "PLANAR_AMBIGUOUS";
  return fact;
}

PoseTransformResult run_transform(const LogoPoseFact & fact, const CameraExtrinsic & extrinsic)
{
  PoseTransformInput input;
  input.stamp_s = 100.0;
  input.position_camera = Vec3{fact.x_m, fact.y_m, fact.z_m};
  input.rotation_available = fact.rotation_valid;
  if (fact.rotation_valid) {
    input.rotation_camera_logo = fact.rotation_camera_logo;
  }
  return transform_pose_to_base(input, nullptr, extrinsic, PoseTransformPolicy{false});
}

bool all_nan(const nvwa_interfaces::msg::RelativeTargetPose & message)
{
  for (double value : message.rotation_target) {
    if (!std::isnan(value)) {
      return false;
    }
  }
  return true;
}
}  // namespace

TEST(RelativePoseMessage, AmbiguousRotationNeverEmitsIdentity)
{
  const LogoPoseFact fact = ambiguous_fact();
  const PoseTransformResult pose = run_transform(fact, measured_mount());
  const auto message = make_relative_pose_message(fact, pose);

  EXPECT_FALSE(message.rotation_valid) << "姿态不可观测就不能声称有效";
  EXPECT_TRUE(all_nan(message)) << "九个元素必须全是 NaN，不许残留单位矩阵";
  EXPECT_TRUE(std::isnan(message.yaw_rad));

  // 但平移仍然可用：二义解的深度差通常很小，直接丢掉位置是浪费证据
  EXPECT_TRUE(message.valid);
  EXPECT_NEAR(message.x_m, 1.10, kTol) << "位置仍按车体系正确变换（0.1 m 安装偏移）";
  EXPECT_EQ(message.source_level, 1);
  EXPECT_EQ(message.reason, std::string("PLANAR_AMBIGUOUS"));
}

TEST(RelativePoseMessage, NoCandidatePoseYieldsAllInvalid)
{
  // PnP 没有候选位姿 -> bearing_only，x/y/z 全 NaN
  LogoPoseFact fact;
  fact.valid = false;
  fact.bearing_only = true;
  fact.source_level = 3;
  fact.reason = "POSE_MISSING";
  const PoseTransformResult pose = run_transform(fact, measured_mount());
  const auto message = make_relative_pose_message(fact, pose);

  EXPECT_FALSE(message.valid);
  EXPECT_FALSE(message.rotation_valid);
  EXPECT_TRUE(all_nan(message));
  EXPECT_TRUE(std::isnan(message.x_m));
  EXPECT_TRUE(std::isnan(message.z_m));
  EXPECT_EQ(message.source_level, 3);
}

TEST(RelativePoseMessage, ObservableRotationIsTransformedNotCopied)
{
  const LogoPoseFact fact = pnp_fact_with_rotation();
  const PoseTransformResult pose = run_transform(fact, measured_mount());
  const auto message = make_relative_pose_message(fact, pose);

  ASSERT_TRUE(message.rotation_valid);
  EXPECT_EQ(message.header.frame_id, std::string(kRobotBaseFrame));
  // 光轴系恒等旋转经过零位安装后应当是 R_nominal，而不是原封不动的单位矩阵
  EXPECT_NEAR(message.rotation_target[2], 1.0, kTol) << "row0col2 应为 1（光轴->车前）";
  EXPECT_NEAR(message.rotation_target[3], -1.0, kTol);
  EXPECT_GT(std::fabs(message.rotation_target[0] - 1.0), 0.9) << "不能是单位矩阵";
  // 这里姿态是**可观测**的：目标 x 轴（= 光轴系 x = 相机右侧）转到车体后是 (0,-1,0)，
  // 落在水平面内，所以绕 z 的朝向有定义，等于 -90°。
  // 退化（NaN）只发生在目标 x 轴接近竖直的姿态 —— 那条由 pose_transform 的
  // VerticalLogoHasNoBaseHeadingButKeepsPosition 覆盖，不要在这里重复断言。
  EXPECT_FALSE(std::isnan(message.yaw_rad));
  EXPECT_NEAR(message.yaw_rad, -M_PI / 2.0, 1e-9);
}

TEST(RelativePoseMessage, NonFiniteRotationIsNotPublished)
{
  // 姿态矩阵数值退化：位置仍可发，姿态必须作废
  LogoPoseFact fact = pnp_fact_with_rotation();
  fact.rotation_camera_logo[0][0] = kNaN;
  const PoseTransformResult pose = run_transform(fact, measured_mount());
  const auto message = make_relative_pose_message(fact, pose);

  EXPECT_FALSE(message.rotation_valid);
  EXPECT_TRUE(all_nan(message));
  EXPECT_TRUE(message.valid) << "位置与姿态是两件事，不能因为姿态坏了丢掉位置";
}

TEST(RelativePoseMessage, UnusableExtrinsicKeepsOpticalFrameAndCameraRotation)
{
  const LogoPoseFact fact = pnp_fact_with_rotation();
  const PoseTransformResult pose = run_transform(fact, no_mount());
  const auto message = make_relative_pose_message(fact, pose);

  EXPECT_EQ(message.header.frame_id, std::string(kCameraOpticalFrame));
  // 光轴系下这份矩阵本身就是真实测量（frame_id 已经说明是光轴系）
  EXPECT_TRUE(message.rotation_valid);
  EXPECT_NEAR(message.rotation_target[0], 1.0, kTol);
  EXPECT_NEAR(message.z_m, 1.0, kTol) << "未转换时保留光轴系原值";
}

TEST(RelativePoseMessage, LostMessageIsExplicitlyInvalid)
{
  const auto message = make_lost_relative_pose();
  EXPECT_FALSE(message.valid);
  EXPECT_FALSE(message.rotation_valid);
  EXPECT_TRUE(all_nan(message));
  EXPECT_TRUE(std::isnan(message.x_m));
  EXPECT_TRUE(std::isnan(message.y_m));
  EXPECT_TRUE(std::isnan(message.z_m));
  EXPECT_TRUE(std::isnan(message.yaw_rad));
  EXPECT_TRUE(std::isnan(message.covariance[0]));
  EXPECT_EQ(message.reason, std::string("LOST"));
}

TEST(RelativePoseMessage, OutOfRangePoseStillDeclaresValidFlagOnlyForReferencePoint)
{
  // 记录语义：valid 只表达"参考点平移可用"。倾角二义时 valid=true 且 rotation_valid=false，
  // 下游不能把 valid 当成"位姿完整"。
  const LogoPoseFact fact = ambiguous_fact();
  const auto message = make_relative_pose_message(fact, run_transform(fact, measured_mount()));
  EXPECT_TRUE(message.valid);
  EXPECT_FALSE(message.rotation_valid);
  EXPECT_NE(message.valid, message.rotation_valid);
}

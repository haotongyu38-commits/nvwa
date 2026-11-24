// 相机位姿 -> 车体系的变换层（R3.1）。
//
// 三条要在测试里被钉住的性质：
//   1. 平移必须生效（缺了它 = 约 10 cm 系统偏差）；
//   2. TF 必须按**采集时刻**查，查不到就保持光轴系，不许用最新变换或静态度量顶替；
//   3. 位置和姿态共用同一个外参，frame_id 与数值永远同源。

#include "nvwa_tr_servo/pose_transform.hpp"

#include <cmath>
#include <limits>
#include <string>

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
using nvwa::servo::pose_reason::kInputNonFinite;
using nvwa::servo::pose_reason::kNoExtrinsic;
using nvwa::servo::pose_reason::kOk;
using nvwa::servo::pose_reason::kTfStampMissing;
using nvwa::servo::pose_reason::kTfUnavailable;
using nvwa::servo::PoseTransformInput;
using nvwa::servo::PoseTransformPolicy;
using nvwa::servo::PoseTransformResult;
using nvwa::servo::transform_pose_to_base;

constexpr double kPi = 3.14159265358979323846;
constexpr double kTol = 1e-9;

const Matrix3 kIdentity{{
  {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};

PoseTransformInput input_at(double stamp_s, Vec3 position, bool with_rotation = false,
                            Matrix3 rotation = kIdentity)
{
  PoseTransformInput input;
  input.stamp_s = stamp_s;
  input.position_camera = position;
  input.rotation_available = with_rotation;
  input.rotation_camera_logo = rotation;
  return input;
}

CameraExtrinsic mount_10cm_forward()
{
  return make_static_extrinsic(Vec3{0.10, 0.0, 0.0}, 0.0, 0.0, 0.0, "calib.yaml");
}

CameraExtrinsic undeclared_mount()
{
  return make_extrinsic(CameraExtrinsicConfig{});  // declared=false
}

Matrix3 mat_mul(const Matrix3 & a, const Matrix3 & b)
{
  Matrix3 out{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
    }
  }
  return out;
}

Matrix3 transpose(const Matrix3 & m)
{
  Matrix3 out{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out[r][c] = m[c][r];
    }
  }
  return out;
}

Vec3 column(const Matrix3 & m, int c)
{
  return Vec3{m[0][c], m[1][c], m[2][c]};
}
}  // namespace

// ---------------- 静态外参路径 ----------------

TEST(PoseTransform, StaticExtrinsicPutsPoseInBaseFrameWithTranslation)
{
  const PoseTransformResult result = transform_pose_to_base(
    input_at(10.0, Vec3{0.0, 0.0, 1.0}), nullptr, mount_10cm_forward(),
    PoseTransformPolicy{false});
  ASSERT_TRUE(result.position_in_base);
  EXPECT_EQ(result.frame_id, std::string(kRobotBaseFrame));
  EXPECT_EQ(result.reason, std::string(kOk));
  EXPECT_NEAR(result.position.x, 1.10, kTol) << "前方 1 m 目标 + 10 cm 安装偏移";
  EXPECT_NEAR(result.position.y, 0.0, kTol);
  EXPECT_NEAR(result.position.z, 0.0, kTol);
}

TEST(PoseTransform, TranslationCannotBeSilentlyDropped)
{
  // 回归：改造前只做旋转，会给出 1.0 而不是 1.1。
  const PoseTransformResult rotated_only = transform_pose_to_base(
    input_at(10.0, Vec3{0.0, 0.0, 1.0}), nullptr,
    make_static_extrinsic(Vec3{0.0, 0.0, 0.0}, 0.0, 0.0, 0.0, "calib.yaml"),
    PoseTransformPolicy{false});
  const PoseTransformResult correct = transform_pose_to_base(
    input_at(10.0, Vec3{0.0, 0.0, 1.0}), nullptr, mount_10cm_forward(),
    PoseTransformPolicy{false});
  ASSERT_TRUE(rotated_only.position_in_base);
  ASSERT_TRUE(correct.position_in_base);
  EXPECT_NEAR(correct.position.x - rotated_only.position.x, 0.10, 1e-6);
}

TEST(PoseTransform, UnusableExtrinsicKeepsOpticalFrameAndOriginalValues)
{
  const PoseTransformResult result = transform_pose_to_base(
    input_at(10.0, Vec3{0.1, -0.2, 1.5}), nullptr, undeclared_mount(),
    PoseTransformPolicy{false});
  EXPECT_FALSE(result.position_in_base);
  EXPECT_EQ(result.frame_id, std::string(kCameraOpticalFrame));
  EXPECT_EQ(result.reason, std::string(kNoExtrinsic));
  EXPECT_NEAR(result.position.z, 1.5, kTol) << "没转成功就原样保留光轴系数值";
  EXPECT_NEAR(result.position.x, 0.1, kTol);
  EXPECT_EQ(result.detail, std::string("MOUNT_NOT_DECLARED"));
}

TEST(PoseTransform, NonFiniteInputIsRejectedWithExplicitReason)
{
  const PoseTransformResult result = transform_pose_to_base(
    input_at(10.0, Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0}), nullptr,
    mount_10cm_forward(), PoseTransformPolicy{false});
  EXPECT_FALSE(result.position_in_base);
  EXPECT_EQ(result.frame_id, std::string(kCameraOpticalFrame));
  EXPECT_EQ(result.reason, std::string(kInputNonFinite));
}

// ---------------- TF 路径 ----------------

TEST(PoseTransform, TfIsQueriedAtTheCaptureStamp)
{
  double seen_stamp = -1.0;
  auto provider = [&seen_stamp](double stamp_s, CameraExtrinsic & out, std::string &) {
    seen_stamp = stamp_s;
    out = make_static_extrinsic(Vec3{0.02, 0.0, 0.30}, 0.0, 0.0, 0.0, "tf:base_link<-camera");
    return true;
  };
  const PoseTransformResult result = transform_pose_to_base(
    input_at(1234.5678, Vec3{0.0, 0.0, 1.0}), provider, CameraExtrinsic{},
    PoseTransformPolicy{true});
  EXPECT_NEAR(seen_stamp, 1234.5678, kTol) << "必须按采集时刻查，不是处理时刻";
  ASSERT_TRUE(result.position_in_base);
  EXPECT_NEAR(result.position.z, 0.30, 1e-9);
}

TEST(PoseTransform, TfFailureDoesNotFallBackToStaticExtrinsic)
{
  // policy=prefer_tf 表示"以 TF 为准"。TF 查不到时偷偷改用发动机静态外参，
  // 等于在运维不知情的情况下换了坐标来源。
  bool called = false;
  auto provider = [&called](double, CameraExtrinsic &, std::string & detail) {
    called = true;
    detail = "lookup would require extrapolation";
    return false;
  };
  const PoseTransformResult result = transform_pose_to_base(
    input_at(10.0, Vec3{0.0, 0.0, 1.0}), provider, mount_10cm_forward(),
    PoseTransformPolicy{true});
  EXPECT_TRUE(called);
  EXPECT_FALSE(result.position_in_base);
  EXPECT_EQ(result.frame_id, std::string(kCameraOpticalFrame));
  EXPECT_EQ(result.reason, std::string(kTfUnavailable));
  EXPECT_NEAR(result.position.z, 1.0, kTol) << "不得回退成静态外参的 1.1";
  EXPECT_EQ(result.detail, std::string("lookup would require extrapolation"));
}

TEST(PoseTransform, TfPolicyWithoutStampIsRefused)
{
  bool called = false;
  auto provider = [&called](double, CameraExtrinsic &, std::string &) {
    called = true;
    return true;
  };
  const PoseTransformResult result = transform_pose_to_base(
    input_at(std::numeric_limits<double>::quiet_NaN(), Vec3{0.0, 0.0, 1.0}), provider,
    CameraExtrinsic{}, PoseTransformPolicy{true});
  EXPECT_FALSE(called) << "没有采集时刻就不许去查 TF（会退化成最新变换）";
  EXPECT_EQ(result.reason, std::string(kTfStampMissing));
  EXPECT_EQ(result.frame_id, std::string(kCameraOpticalFrame));
}

TEST(PoseTransform, TfPolicyWithoutProviderIsExplicit)
{
  const PoseTransformResult result = transform_pose_to_base(
    input_at(10.0, Vec3{0.0, 0.0, 1.0}), nullptr, CameraExtrinsic{},
    PoseTransformPolicy{true});
  EXPECT_EQ(result.reason, std::string(kTfUnavailable));
  EXPECT_FALSE(result.position_in_base);
}

// ---------------- 位置与姿态一致 ----------------

TEST(PoseTransform, PositionAndRotationUseTheSameExtrinsic)
{
  const CameraExtrinsic extrinsic =
    make_static_extrinsic(Vec3{0.1, 0.05, 0.2}, 0.0, 0.0, 30.0 * kPi / 180.0, "calib.yaml");
  const Matrix3 rotation_camera{{
    {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}};
  const PoseTransformResult result = transform_pose_to_base(
    input_at(10.0, Vec3{0.0, 0.0, 1.0}, true, rotation_camera), nullptr, extrinsic,
    PoseTransformPolicy{false});
  ASSERT_TRUE(result.position_in_base);
  ASSERT_TRUE(result.rotation_in_base);
  // 期望：R_base = R_extrinsic * R_camera
  const Matrix3 expected = mat_mul(extrinsic.base_from_camera().rotation, rotation_camera);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      EXPECT_NEAR(result.rotation[r][c], expected[r][c], 1e-9) << "r" << r << "c" << c;
    }
  }
  // 姿态确实被变换过，而不是透传
  EXPECT_GT(std::fabs(result.rotation[0][1] - rotation_camera[0][1]), 1e-6);
}

TEST(PoseTransform, MissingRotationKeepsPositionButLeavesYawUnknown)
{
  const PoseTransformResult result = transform_pose_to_base(
    input_at(10.0, Vec3{0.0, 0.0, 1.0}), nullptr, mount_10cm_forward(),
    PoseTransformPolicy{false});
  EXPECT_TRUE(result.position_in_base);
  EXPECT_FALSE(result.yaw_valid);
  EXPECT_TRUE(std::isnan(result.yaw_rad)) << "没有姿态就必须是 NaN，不许给 0";
}

TEST(PoseTransform, VerticalLogoHasNoBaseHeadingButKeepsPosition)
{
  // 正对镜头的平面 Logo 是"竖在车前的牌子"，其 x 轴转到车体系后近似竖直，
  // 绕 z 的朝向无定义。位置仍然有效 —— 这正是需要"分自由度"表达的场景。
  const CameraExtrinsic extrinsic = mount_10cm_forward();
  const Matrix3 rotation_base_target{{
    {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}}};  // x 轴 = base +z
  const Matrix3 rotation_camera =
    mat_mul(transpose(extrinsic.base_from_camera().rotation), rotation_base_target);
  const PoseTransformResult result = transform_pose_to_base(
    input_at(10.0, Vec3{0.0, 0.0, 1.0}, true, rotation_camera), nullptr, extrinsic,
    PoseTransformPolicy{false});
  ASSERT_TRUE(result.position_in_base);
  ASSERT_TRUE(result.rotation_in_base);
  EXPECT_FALSE(result.yaw_valid) << "竖立平面没有绕 z 的朝向";
  EXPECT_TRUE(std::isnan(result.yaw_rad));
  EXPECT_NEAR(result.position.x, 1.10, kTol);
}

TEST(PoseTransform, FlatInPlaneRotationStillYieldsHeading)
{
  // 反过来：目标 x 轴落在水平面内时，朝向角必须给出来。
  const CameraExtrinsic extrinsic = mount_10cm_forward();
  const Matrix3 rotation_base_target{{
    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};  // x 轴 = base +x
  const Matrix3 rotation_camera =
    mat_mul(transpose(extrinsic.base_from_camera().rotation), rotation_base_target);
  const PoseTransformResult result = transform_pose_to_base(
    input_at(10.0, Vec3{0.0, 0.0, 1.0}, true, rotation_camera), nullptr, extrinsic,
    PoseTransformPolicy{false});
  ASSERT_TRUE(result.rotation_in_base);
  EXPECT_TRUE(result.yaw_valid);
  EXPECT_NEAR(result.yaw_rad, 0.0, 1e-9);
  // 与位置一样，姿态的 x 轴必须指向 base +x
  EXPECT_NEAR(column(result.rotation, 0).x, 1.0, 1e-9);
}

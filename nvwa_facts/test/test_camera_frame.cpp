// 相机外参契约（R3.1）：完整刚体变换 p_base = R·p_camera + t。
//
// 第一轮只有 yaw/pitch 旋转，**没有平移**：相机光心若在车体前方 10 cm，
// 即使 PnP 距离完全准确，发布的目标位置也带 10 cm 系统偏差。
// 这一组用例把"平移不可省"和"六自由度不全就不许宣称在 base_link"钉死。

#include "nvwa_facts/camera_frame.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

using nvwa::facts::camera_point_to_base;
using nvwa::facts::camera_rotation_to_base;
using nvwa::facts::CameraExtrinsic;
using nvwa::facts::CameraExtrinsicConfig;
using nvwa::facts::ExtrinsicSource;
using nvwa::facts::heading_about_z;
using nvwa::facts::kCameraOpticalFrame;
using nvwa::facts::kRobotBaseFrame;
using nvwa::facts::make_extrinsic;
using nvwa::facts::make_extrinsic_from_transform;
using nvwa::facts::make_static_extrinsic;
using nvwa::facts::Matrix3;
using nvwa::facts::pose_frame_id;
using nvwa::facts::Vec3;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTolerance = 1e-9;

CameraExtrinsic at_origin()
{
  return make_static_extrinsic(Vec3{0.0, 0.0, 0.0}, 0.0, 0.0, 0.0, "test.yaml");
}

CameraExtrinsic at(Vec3 translation, double roll = 0.0, double pitch = 0.0, double yaw = 0.0)
{
  return make_static_extrinsic(translation, roll, pitch, yaw, "test.yaml");
}

void expect_vec(const Vec3 & actual, double x, double y, double z)
{
  EXPECT_NEAR(actual.x, x, kTolerance);
  EXPECT_NEAR(actual.y, y, kTolerance);
  EXPECT_NEAR(actual.z, z, kTolerance);
}

bool orthonormal(const Matrix3 & m, double tolerance = 1e-9)
{
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < 3; ++b) {
      double dot = 0.0;
      for (int row = 0; row < 3; ++row) {
        dot += m[row][a] * m[row][b];
      }
      const double expected = (a == b) ? 1.0 : 0.0;
      if (std::fabs(dot - expected) > tolerance) {
        return false;
      }
    }
  }
  return true;
}
}  // namespace

// ---------------- 零位安装：轴映射 ----------------

TEST(CameraExtrinsic, NominalMountMapsOpticalAxesToBase)
{
  const CameraExtrinsic extrinsic = at_origin();
  expect_vec(camera_point_to_base(Vec3{0.0, 0.0, 1.0}, extrinsic), 1.0, 0.0, 0.0);
  expect_vec(camera_point_to_base(Vec3{1.0, 0.0, 0.0}, extrinsic), 0.0, -1.0, 0.0);
  expect_vec(camera_point_to_base(Vec3{0.0, 1.0, 0.0}, extrinsic), 0.0, 0.0, -1.0);
}

TEST(CameraExtrinsic, MountRotationIsOrthonormal)
{
  const double angles[] = {0.0, 15.0 * kPi / 180.0, 45.0 * kPi / 180.0, kPi / 2.0};
  for (double roll : angles) {
    for (double pitch : angles) {
      for (double yaw : angles) {
        const CameraExtrinsic extrinsic =
          at(Vec3{0.03, -0.02, 0.25}, roll, pitch, yaw);
        EXPECT_TRUE(orthonormal(extrinsic.base_from_camera().rotation))
          << "roll=" << roll << " pitch=" << pitch << " yaw=" << yaw;
      }
    }
  }
}

// ---------------- 平移项（R3.1 的核心缺陷）----------------

TEST(CameraExtrinsic, TranslationShiftsTheOrigin)
{
  // 相机光心在车体前方 10 cm：光轴系原点应落到 base (0.1, 0, 0)
  const CameraExtrinsic extrinsic = at(Vec3{0.10, 0.0, 0.0});
  expect_vec(camera_point_to_base(Vec3{0.0, 0.0, 0.0}, extrinsic), 0.10, 0.0, 0.0);
  // 正前方 1 m 的目标在 base 下是 1.1 m
  expect_vec(camera_point_to_base(Vec3{0.0, 0.0, 1.0}, extrinsic), 1.10, 0.0, 0.0);
}

TEST(CameraExtrinsic, MissingTranslationWouldCostTenCentimeters)
{
  // 回归：只做旋转、不做平移时，同一个点会差出整整一个安装偏移量。
  const CameraExtrinsic correct = at(Vec3{0.10, 0.0, 0.0});
  const CameraExtrinsic rotation_only = at(Vec3{0.0, 0.0, 0.0});
  const Vec3 point{0.0, 0.0, 1.0};
  const Vec3 a = camera_point_to_base(point, correct);
  const Vec3 b = camera_point_to_base(point, rotation_only);
  EXPECT_NEAR(a.x - b.x, 0.10, kTolerance) << "平移项必须是 0.10 m，不能被忽略";
  EXPECT_GT(std::fabs(a.x - b.x), 0.05) << "这就是审查指出的约 10 cm 系统偏差";
}

TEST(CameraExtrinsic, LateralAndVerticalOffsetsAreHonoured)
{
  const CameraExtrinsic extrinsic = at(Vec3{0.05, 0.12, 0.30});
  expect_vec(camera_point_to_base(Vec3{0.0, 0.0, 0.0}, extrinsic), 0.05, 0.12, 0.30);
}

TEST(CameraExtrinsic, TranslationAndRotationComposeInTheRightOrder)
{
  // 先把光轴系转到车体系，再加平移 —— 顺序搞反会得到完全不同（且错误）的位置。
  const CameraExtrinsic extrinsic = at(Vec3{0.10, 0.0, 0.0});
  // 光轴 (0,0,1) 先转到 base (1,0,0)，再加平移 => (1.1, 0, 0)
  expect_vec(camera_point_to_base(Vec3{0.0, 0.0, 1.0}, extrinsic), 1.10, 0.0, 0.0);
  // 若顺序反了（先平移再旋转），结果会是 (1.0, 0, 0) + 旋转后的 (0.1,0,0)…
  const Vec3 wrong_order = Vec3{1.0, 0.0, 0.0};
  EXPECT_GT(std::fabs(camera_point_to_base(Vec3{0.0, 0.0, 1.0}, extrinsic).x - wrong_order.x),
    1e-6);
}

// ---------------- 旋转项 ----------------

TEST(CameraExtrinsic, PitchNinetyDegreesLooksStraightDown)
{
  const CameraExtrinsic extrinsic = at(Vec3{}, 0.0, kPi / 2.0);
  expect_vec(camera_point_to_base(Vec3{0.0, 0.0, 1.0}, extrinsic), 0.0, 0.0, -1.0);
}

TEST(CameraExtrinsic, YawNinetyDegreesFacesRobotLeft)
{
  const CameraExtrinsic extrinsic = at(Vec3{}, 0.0, 0.0, kPi / 2.0);
  expect_vec(camera_point_to_base(Vec3{0.0, 0.0, 1.0}, extrinsic), 0.0, 1.0, 0.0);
}

TEST(CameraExtrinsic, RotationPreservesDistances)
{
  const CameraExtrinsic extrinsic = at(Vec3{0.2, -0.1, 0.4}, 0.3, -0.2, 1.1);
  const Vec3 a{0.1, -0.2, 1.5};
  const Vec3 b{-0.3, 0.4, 0.9};
  const Vec3 ta = camera_point_to_base(a, extrinsic);
  const Vec3 tb = camera_point_to_base(b, extrinsic);
  const double before = (a - b).norm();
  const double after = (ta - tb).norm();
  EXPECT_NEAR(before, after, 1e-9) << "刚体变换必须保距";
}

// ---------------- 可用性与来源 ----------------

TEST(CameraExtrinsic, UndeclaredExtrinsicIsNeverUsable)
{
  const CameraExtrinsic extrinsic;
  EXPECT_FALSE(extrinsic.usable());
  EXPECT_EQ(pose_frame_id(extrinsic), kCameraOpticalFrame);
  const Vec3 converted = camera_point_to_base(Vec3{0.0, 0.0, 1.0}, extrinsic);
  EXPECT_TRUE(std::isnan(converted.x));
  EXPECT_TRUE(std::isnan(converted.y));
  EXPECT_TRUE(std::isnan(converted.z)) << "不可用时必须给 NaN，不许退回原值";
}

TEST(CameraExtrinsic, YawPitchWithoutMeasurementIsNotEnough)
{
  // 审查要求：禁止仅凭 yaw/pitch 就宣布位姿已在 base_link。
  CameraExtrinsic extrinsic;
  extrinsic.yaw_rad = 0.2;
  extrinsic.pitch_rad = 0.1;
  extrinsic.source = ExtrinsicSource::MEASURED_STATIC;
  extrinsic.origin = "hand_written";
  EXPECT_FALSE(extrinsic.usable()) << "measured=false 就不是实测外参";
  EXPECT_EQ(pose_frame_id(extrinsic), kCameraOpticalFrame);
}

TEST(CameraExtrinsic, ExtrinsicWithoutOriginIsNotTraceable)
{
  CameraExtrinsicConfig config;
  config.declared = true;
  config.x_m = 0.1;
  // origin 留空
  const CameraExtrinsic extrinsic = make_extrinsic(config);
  EXPECT_FALSE(extrinsic.usable());
  EXPECT_EQ(extrinsic.unusable_reason, std::string("MOUNT_ORIGIN_MISSING"));
  EXPECT_EQ(pose_frame_id(extrinsic), kCameraOpticalFrame);
}

TEST(CameraExtrinsic, UndeclaredConfigProducesExplicitReason)
{
  const CameraExtrinsic extrinsic = make_extrinsic(CameraExtrinsicConfig{});
  EXPECT_FALSE(extrinsic.usable());
  EXPECT_EQ(extrinsic.unusable_reason, std::string("MOUNT_NOT_DECLARED"));
}

TEST(CameraExtrinsic, ConfigFillsAllSixDegreesOfFreedom)
{
  CameraExtrinsicConfig config;
  config.declared = true;
  config.x_m = 0.12;
  config.y_m = -0.03;
  config.z_m = 0.28;
  config.roll_deg = 0.0;
  config.pitch_deg = 10.0;
  config.yaw_deg = -5.0;
  config.origin = "camera_measured_2026.yaml";
  config.source = "static";
  const CameraExtrinsic extrinsic = make_extrinsic(config);
  ASSERT_TRUE(extrinsic.usable());
  EXPECT_NEAR(extrinsic.base_from_camera_m.x, 0.12, kTolerance);
  EXPECT_NEAR(extrinsic.base_from_camera_m.y, -0.03, kTolerance);
  EXPECT_NEAR(extrinsic.base_from_camera_m.z, 0.28, kTolerance);
  EXPECT_NEAR(extrinsic.pitch_rad, 10.0 * kPi / 180.0, 1e-12);
  EXPECT_NEAR(extrinsic.yaw_rad, -5.0 * kPi / 180.0, 1e-12);
  EXPECT_EQ(pose_frame_id(extrinsic), kRobotBaseFrame);
  EXPECT_EQ(std::string(nvwa::facts::to_string(extrinsic.source)), "static");
}

TEST(CameraExtrinsic, TfSourceIsRecordedDistinctly)
{
  CameraExtrinsicConfig config;
  config.declared = true;
  config.origin = "base_link<-camera_head_optical_frame";
  config.source = "tf";
  const CameraExtrinsic extrinsic = make_extrinsic(config);
  ASSERT_TRUE(extrinsic.usable());
  EXPECT_EQ(extrinsic.source, ExtrinsicSource::TF_RUNTIME);
  EXPECT_EQ(std::string(nvwa::facts::to_string(extrinsic.source)), "tf");
}

TEST(CameraExtrinsic, NonFiniteInputsAreRejected)
{
  const CameraExtrinsic extrinsic = at_origin();
  const Vec3 bad{0.0, std::numeric_limits<double>::infinity(), 1.0};
  EXPECT_TRUE(std::isnan(camera_point_to_base(bad, extrinsic).x));

  CameraExtrinsic broken = at_origin();
  broken.yaw_rad = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(broken.usable());
  EXPECT_TRUE(std::isnan(camera_point_to_base(Vec3{0.0, 0.0, 1.0}, broken).x));
}

// ---------------- 姿态同步变换 ----------------

TEST(CameraExtrinsic, RotationIsTransformedNotPassedThrough)
{
  // 零位安装下：R(base<-logo) = R_nominal * R(cam<-logo)
  const CameraExtrinsic extrinsic = at_origin();
  const Matrix3 identity{{
    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
  Matrix3 rotation_base{};
  ASSERT_TRUE(camera_rotation_to_base(identity, extrinsic, rotation_base));
  // 结果应等于零位旋转本身，而不是恒等（恒等就是"透传"这个 bug）
  EXPECT_TRUE(orthonormal(rotation_base));
  EXPECT_NEAR(rotation_base[0][2], 1.0, kTolerance) << "透传会得到 0";
  EXPECT_NEAR(rotation_base[1][0], -1.0, kTolerance);
}

TEST(CameraExtrinsic, RotationTransformRejectsUnusableExtrinsic)
{
  Matrix3 out{};
  EXPECT_FALSE(camera_rotation_to_base(Matrix3{}, CameraExtrinsic{}, out));
}

TEST(CameraExtrinsic, RotationTransformRejectsNonFiniteMatrix)
{
  Matrix3 bad{{
    {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0},
    {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}}};
  Matrix3 out{};
  EXPECT_FALSE(camera_rotation_to_base(bad, at_origin(), out));
}

// ---------------- 朝向角与退化 ----------------

TEST(CameraExtrinsic, HeadingIsZeroForIdentityRotation)
{
  bool ill_defined = true;
  const Matrix3 identity{{
    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
  const double yaw = heading_about_z(identity, &ill_defined);
  EXPECT_FALSE(ill_defined);
  EXPECT_NEAR(yaw, 0.0, kTolerance);
}

TEST(CameraExtrinsic, HeadingAboutZIsUndefinedWhenXAxisIsVertical)
{
  // 目标 x 轴几乎平行于 z 轴：绕 z 的朝向没有意义，必须给 NaN 而不是噪声。
  bool ill_defined = false;
  const Matrix3 rotation{{
    {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}};
  Matrix3 rotated{{{0.0, 0.0, 1.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}};
  const double yaw = heading_about_z(rotated, &ill_defined);
  EXPECT_TRUE(ill_defined);
  EXPECT_TRUE(std::isnan(yaw));
  // 正常矩阵不应误判
  bool normal_ill = true;
  heading_about_z(rotation, &normal_ill);
  EXPECT_FALSE(normal_ill);
}

// ---------------- 运行时 TF -> 外参（R3.1 要求"优先真实 TF2"）----------------

TEST(CameraExtrinsic, TfTransformConversionIsLossless)
{
  // 任意刚体变换都能无损转成外参：R_offset 的 ZYX 分解不是近似。
  const double angles[] = {0.0, 0.3, -0.7, 1.4};
  for (double roll : angles) {
    for (double pitch : angles) {
      for (double yaw : angles) {
        const nvwa::facts::tf::Transform tf =
          nvwa::facts::tf::Transform::from_rpy({0.08, -0.04, 0.31}, roll, pitch, yaw);
        const CameraExtrinsic extrinsic =
          make_extrinsic_from_transform(tf, "tf:base_link<-camera_head_optical_frame");
        ASSERT_TRUE(extrinsic.usable()) << "roll=" << roll << " pitch=" << pitch << " yaw=" << yaw;
        for (const Vec3 & point : {Vec3{0.0, 0.0, 1.0}, Vec3{0.3, -0.2, 2.0}, Vec3{-0.1, 0.05, 0.4}}) {
          const Vec3 direct = tf.apply(point);
          const Vec3 via_extrinsic = camera_point_to_base(point, extrinsic);
          EXPECT_NEAR(via_extrinsic.x, direct.x, 1e-9);
          EXPECT_NEAR(via_extrinsic.y, direct.y, 1e-9);
          EXPECT_NEAR(via_extrinsic.z, direct.z, 1e-9);
        }
      }
    }
  }
}

TEST(CameraExtrinsic, TfConversionSurvivesGimbalLock)
{
  // pitch=±90° 时 ZYX 分解退化，必须仍能无损往返（否则 TF 路径会静默走偏）。
  for (double pitch : {kPi / 2.0, -kPi / 2.0}) {
    const nvwa::facts::tf::Transform tf =
      nvwa::facts::tf::Transform::from_rpy({0.1, 0.2, 0.3}, 0.5, pitch, 0.9);
    const CameraExtrinsic extrinsic = make_extrinsic_from_transform(tf, "tf:gimbal");
    ASSERT_TRUE(extrinsic.usable());
    const Vec3 direct = tf.apply(Vec3{0.2, 0.1, 1.5});
    const Vec3 via = camera_point_to_base(Vec3{0.2, 0.1, 1.5}, extrinsic);
    EXPECT_NEAR(via.x, direct.x, 1e-9);
    EXPECT_NEAR(via.y, direct.y, 1e-9);
    EXPECT_NEAR(via.z, direct.z, 1e-9);
  }
}

TEST(CameraExtrinsic, TfConversionMarksRuntimeSource)
{
  const CameraExtrinsic extrinsic = make_extrinsic_from_transform(
    nvwa::facts::tf::Transform::identity(), "tf:base_link<-camera");
  ASSERT_TRUE(extrinsic.usable());
  EXPECT_EQ(extrinsic.source, ExtrinsicSource::TF_RUNTIME);
  EXPECT_EQ(pose_frame_id(extrinsic), kRobotBaseFrame);
  // 恒等 TF = 光轴系与车体系重合，不做任何轴换
  expect_vec(camera_point_to_base(Vec3{0.1, 0.2, 0.3}, extrinsic), 0.1, 0.2, 0.3);
}

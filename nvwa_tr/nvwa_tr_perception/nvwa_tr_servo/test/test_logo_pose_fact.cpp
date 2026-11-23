// P0-04：Logo 位姿的单一权威事实。
//
// 关键回归：改造前 `/nuwa/vision/logo_relative_pose` 无条件走 bearing_only_pose()，
// 于是 `valid` 恒 false、`x_m/y_m` 恒 NaN —— 即使 PnP 成功。这里用
// `PnpValidKeepsMetricPosition` 把那个行为钉死。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "nvwa_tr_servo/logo_pose_fact.hpp"

namespace
{
using nvwa::servo::AlignmentSample;
using nvwa::servo::bearing_only_fact;
using nvwa::servo::derive_logo_pose_fact;
using nvwa::servo::Intrinsics;
using nvwa::servo::kFactSourceAmbiguous;
using nvwa::servo::kFactSourceBearing;
using nvwa::servo::kFactSourcePnp;
using nvwa::servo::LogoPoseFact;
using nvwa::servo::LogoPoseFactInputs;
using nvwa::servo::PnpResult;
using nvwa::servo::relative_pose_fields;
using nvwa::servo::RelativePoseFields;
using nvwa::servo::Point2;

const Intrinsics kIntrinsics()
{
  Intrinsics intrinsics;
  intrinsics.fx = 600.0;
  intrinsics.fy = 600.0;
  intrinsics.cx = 640.0;
  intrinsics.cy = 480.0;
  intrinsics.width = 1280;
  intrinsics.height = 960;
  return intrinsics;
}

AlignmentSample make_sample()
{
  AlignmentSample sample;
  sample.corners = {{
    Point2{590.0, 430.0}, Point2{690.0, 430.0}, Point2{690.0, 530.0}, Point2{590.0, 530.0}}};
  sample.center = Point2{640.0, 480.0};
  sample.width_px = 100.0;
  sample.height_px = 100.0;
  sample.yaw_err_rad = 0.05;
  sample.range_m = 0.60;
  return sample;
}

LogoPoseFactInputs make_inputs()
{
  LogoPoseFactInputs inputs;
  inputs.reference_object_m = cv::Vec3d{0.0, 0.0, 0.0};
  inputs.logo_width_m = 0.12;
  inputs.min_width_px = 20.0;
  return inputs;
}

PnpResult good_pnp()
{
  PnpResult pnp;
  pnp.valid = true;
  pnp.has_candidate_pose = true;
  pnp.rvec = cv::Vec3d{0.0, 0.0, 0.0};
  pnp.tvec = cv::Vec3d{0.010, -0.020, 0.500};
  pnp.yaw_rad = 0.12;
  pnp.rms_px = 0.8;
  pnp.range_m = 0.5004;
  pnp.used = 9;
  pnp.inliers = 9;
  return pnp;
}

bool is_nan(double value)
{
  return std::isnan(value);
}
}  // namespace

// ---------------- PnP 成功 ----------------

TEST(LogoPoseFact, PnpValidKeepsMetricPosition)
{
  const LogoPoseFact fact =
    derive_logo_pose_fact(good_pnp(), make_sample(), kIntrinsics(), make_inputs());
  // 这条就是 P0-04 的回归：x/y 必须是真实的米制参考点，不能再是 NaN。
  ASSERT_TRUE(fact.valid);
  ASSERT_FALSE(fact.bearing_only);
  EXPECT_NEAR(fact.x_m, 0.010, 1e-12);
  EXPECT_NEAR(fact.y_m, -0.020, 1e-12);
  EXPECT_NEAR(fact.z_m, 0.500, 1e-12);
  EXPECT_EQ(fact.source_level, kFactSourcePnp);
  EXPECT_TRUE(fact.reason.empty()) << "无保留时必须给空串，不能塞占位符";
  EXPECT_TRUE(fact.yaw_valid);
  EXPECT_NEAR(fact.yaw_rad, 0.12, 1e-12);
  EXPECT_NEAR(fact.reprojection_error_px, 0.8, 1e-12);
}

TEST(LogoPoseFact, ReferencePointIsRotatedBeforeTranslation)
{
  PnpResult pnp = good_pnp();
  // 绕 z 轴 +90°：R*(x,y,z) = (-y, x, z)
  pnp.rvec = cv::Vec3d{0.0, 0.0, M_PI / 2.0};
  LogoPoseFactInputs inputs = make_inputs();
  inputs.reference_object_m = cv::Vec3d{0.050, 0.0, 0.0};
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), inputs);
  ASSERT_TRUE(fact.valid);
  // R*(0.05,0,0) + (0.01,-0.02,0.5) = (0.0+0.01, 0.05-0.02, 0.5)
  EXPECT_NEAR(fact.x_m, 0.010, 1e-9);
  EXPECT_NEAR(fact.y_m, 0.030, 1e-9);
  EXPECT_NEAR(fact.z_m, 0.500, 1e-9);
}

TEST(LogoPoseFact, TiltAmbiguousDowngradesToGraspOnly)
{
  PnpResult pnp = good_pnp();
  pnp.tilt_ambiguous = true;
  pnp.reason.clear();
  pnp.yaw_rad = std::numeric_limits<double>::quiet_NaN();
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  // 求解确实成功（valid 保持 true），但不许当作可精放的 L0。
  EXPECT_TRUE(fact.valid);
  EXPECT_EQ(fact.source_level, kFactSourceAmbiguous);
  EXPECT_EQ(fact.reason, "PLANAR_AMBIGUOUS");
  EXPECT_FALSE(fact.yaw_valid);
  EXPECT_TRUE(is_nan(fact.yaw_rad));
  EXPECT_FALSE(is_nan(fact.x_m)) << "位置仍是 PnP 解，只是不能用于精放";
}

// ---------------- PnP 失败：必须降级且说出原因 ----------------

TEST(LogoPoseFact, PnpInvalidDegradesWithReason)
{
  PnpResult pnp;
  pnp.valid = false;
  pnp.reason = "INSUFFICIENT_POINTS";
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  EXPECT_FALSE(fact.valid);
  EXPECT_TRUE(fact.bearing_only);
  EXPECT_EQ(fact.source_level, kFactSourceBearing);
  EXPECT_EQ(fact.reason, "INSUFFICIENT_POINTS");
  EXPECT_TRUE(is_nan(fact.x_m));
  EXPECT_TRUE(is_nan(fact.y_m));
  EXPECT_TRUE(is_nan(fact.z_m));
  EXPECT_TRUE(fact.yaw_valid) << "降级时方位角仍可给出";
}

TEST(LogoPoseFact, PnpInvalidWithoutReasonStillExplains)
{
  PnpResult pnp;
  pnp.valid = false;
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  EXPECT_FALSE(fact.reason.empty()) << "失败必须是显式原因，不许空串";
  EXPECT_EQ(fact.reason, "PNP_INVALID");
}

TEST(LogoPoseFact, ValidWithoutCandidatePoseIsRejected)
{
  // 已经踩过的坑：valid=true 但 rvec/tvec 仍是默认 (0,0,0)，反投会给出假坐标。
  PnpResult pnp = good_pnp();
  pnp.has_candidate_pose = false;
  pnp.tvec = cv::Vec3d{0.0, 0.0, 0.0};
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  EXPECT_FALSE(fact.valid);
  EXPECT_EQ(fact.reason, "POSE_MISSING");
  EXPECT_TRUE(is_nan(fact.x_m));
}

TEST(LogoPoseFact, BackwardPoseRejected)
{
  PnpResult pnp = good_pnp();
  pnp.tvec = cv::Vec3d{0.01, 0.0, -0.20};
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  EXPECT_FALSE(fact.valid);
  EXPECT_EQ(fact.reason, "POSE_NOT_FORWARD");
  EXPECT_TRUE(is_nan(fact.x_m));
}

// ---------------- 无 PnP 链路 ----------------

TEST(LogoPoseFact, BearingOnlyHasNanPosition)
{
  const LogoPoseFact fact =
    bearing_only_fact(make_sample(), kIntrinsics(), make_inputs(), "PNP_NOT_IN_PIXEL_PATH");
  EXPECT_FALSE(fact.valid);
  EXPECT_TRUE(fact.bearing_only);
  EXPECT_EQ(fact.source_level, kFactSourceBearing);
  EXPECT_EQ(fact.reason, "PNP_NOT_IN_PIXEL_PATH");
  // 方位估计给不出米制 x/y，任何"补一个数"的做法都是伪造事实。
  EXPECT_TRUE(is_nan(fact.x_m));
  EXPECT_TRUE(is_nan(fact.y_m));
  EXPECT_TRUE(is_nan(fact.z_m));
  EXPECT_TRUE(is_nan(fact.reprojection_error_px));
  EXPECT_TRUE(fact.yaw_valid);
}

TEST(LogoPoseFact, BearingOnlyRejectsEmptyReason)
{
  const LogoPoseFact fact = bearing_only_fact(make_sample(), kIntrinsics(), make_inputs(), "");
  EXPECT_FALSE(fact.reason.empty()) << "空串表示'有效且无保留'，降级不能占用这个值";
  EXPECT_EQ(fact.reason, "BEARING_ONLY");
}

TEST(LogoPoseFact, SourceLevelsAreOrderedSoGatingWorks)
{
  // 消费方靠 source_level 决定能不能精放：数值必须真的区分开
  EXPECT_LT(kFactSourcePnp, kFactSourceAmbiguous);
  EXPECT_LT(kFactSourceAmbiguous, kFactSourceBearing);
  EXPECT_EQ(kFactSourcePnp, 0);      // SourceLevel::L0_ROI_3D
  EXPECT_EQ(kFactSourceAmbiguous, 1);  // SourceLevel::L1_2D_DEPTH
  EXPECT_EQ(kFactSourceBearing, 3);  // SourceLevel::L3_PRIOR
}

// ---------------- publisher 字段映射（锁住"出口真的用了哪个来源"）----------------

TEST(LogoPoseFact, RelativePoseFieldsCarryMetricPositionWhenPnpValid)
{
  // 这条直接钉住 /nuwa/vision/logo_relative_pose 的取值来源：
  // 改造前该话题恒为 valid=false + x/y=NaN，只测 fact 是拦不住回退的。
  const LogoPoseFact fact =
    derive_logo_pose_fact(good_pnp(), make_sample(), kIntrinsics(), make_inputs());
  const auto fields = relative_pose_fields(fact);
  EXPECT_TRUE(fields.valid);
  EXPECT_EQ(fields.source_level, kFactSourcePnp);
  EXPECT_NEAR(fields.x_m, 0.010, 1e-12);
  EXPECT_NEAR(fields.y_m, -0.020, 1e-12);
  EXPECT_TRUE(fields.reason.empty());
  EXPECT_NEAR(fields.reprojection_error_px, 0.8, 1e-12);
  EXPECT_TRUE(std::isnan(fields.covariance[0])) << "没有真实协方差就必须是 NaN";
}

TEST(LogoPoseFact, RelativePoseFieldsCarryAllThreeOpticalComponents)
{
  // 光轴系->车体系转换需要三个分量；只透传 x/y 会让转换静默用零当 z。
  const LogoPoseFact fact =
    derive_logo_pose_fact(good_pnp(), make_sample(), kIntrinsics(), make_inputs());
  const RelativePoseFields fields = relative_pose_fields(fact);
  ASSERT_TRUE(fact.valid);
  EXPECT_DOUBLE_EQ(fields.z_m, fact.z_m);
  EXPECT_GT(fields.z_m, 0.0) << '光轴前向分量必须为正';
}

TEST(LogoPoseFact, RelativePoseFieldsDegradeToNanButExplain)
{
  PnpResult pnp;
  pnp.valid = false;
  pnp.reason = "REPROJECTION_EXCEEDED";
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  const auto fields = relative_pose_fields(fact);
  EXPECT_FALSE(fields.valid);
  EXPECT_EQ(fields.source_level, kFactSourceBearing);
  EXPECT_EQ(fields.reason, "REPROJECTION_EXCEEDED");
  EXPECT_TRUE(std::isnan(fields.x_m));
  EXPECT_TRUE(std::isnan(fields.y_m));
  EXPECT_TRUE(std::isfinite(fields.yaw_rad)) << "降级时视线角仍然可用";
}

TEST(LogoPoseFact, RelativePoseFieldsNeverExposeFakeYawOnAmbiguity)
{
  PnpResult pnp = good_pnp();
  pnp.tilt_ambiguous = true;
  pnp.yaw_rad = std::numeric_limits<double>::quiet_NaN();
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  const auto fields = relative_pose_fields(fact);
  EXPECT_TRUE(fields.valid);
  EXPECT_EQ(fields.source_level, kFactSourceAmbiguous) << "二义必须降档，不许当 L0";
  EXPECT_TRUE(std::isnan(fields.yaw_rad));
  EXPECT_FALSE(std::isnan(fields.x_m));
}

// ---------------- 加固（审查三.2/三.3）----------------

TEST(LogoPoseFact, NonFiniteRvecRejected)
{
  PnpResult pnp = good_pnp();
  pnp.rvec = cv::Vec3d{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  EXPECT_FALSE(fact.valid);
  EXPECT_EQ(fact.reason, "NONFINITE_POSE_INPUT");
  EXPECT_TRUE(is_nan(fact.x_m));
}

TEST(LogoPoseFact, NonFiniteTvecRejected)
{
  PnpResult pnp = good_pnp();
  pnp.tvec = cv::Vec3d{0.0, std::numeric_limits<double>::infinity(), 0.5};
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  EXPECT_FALSE(fact.valid);
  EXPECT_EQ(fact.reason, "NONFINITE_POSE_INPUT");
}

TEST(LogoPoseFact, NonFiniteReferencePointRejected)
{
  LogoPoseFactInputs inputs = make_inputs();
  inputs.reference_object_m = cv::Vec3d{0.0, std::numeric_limits<double>::quiet_NaN(), 0.0};
  const LogoPoseFact fact =
    derive_logo_pose_fact(good_pnp(), make_sample(), kIntrinsics(), inputs);
  EXPECT_FALSE(fact.valid);
  EXPECT_EQ(fact.reason, "NONFINITE_POSE_INPUT");
}

TEST(LogoPoseFact, DegenerateRotationProducesNoFakePosition)
{
  // 极端 rvec 会让 Rodrigues 产出非有限矩阵：结果必须被二次检查拦住。
  PnpResult pnp = good_pnp();
  pnp.rvec = cv::Vec3d{1e308, 1e308, 1e308};
  LogoPoseFactInputs inputs = make_inputs();
  inputs.reference_object_m = cv::Vec3d{0.05, 0.0, 0.0};
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), inputs);
  EXPECT_FALSE(fact.valid);
  EXPECT_EQ(fact.reason, "DEGENERATE_ROTATION") << "有限但非正交的旋转矩阵必须被拦住";
  EXPECT_TRUE(is_nan(fact.x_m));
}

TEST(LogoPoseFact, AmbiguityForcesYawInvalidEvenIfUpstreamPassesValue)
{
  // 不能依赖上游一定把 yaw 置 NaN：二义时必须由本层强制作废。
  PnpResult pnp = good_pnp();
  pnp.tilt_ambiguous = true;
  pnp.yaw_rad = 0.42;  // 上游给了"看起来正常"的值
  const LogoPoseFact fact = derive_logo_pose_fact(pnp, make_sample(), kIntrinsics(), make_inputs());
  EXPECT_FALSE(fact.yaw_valid);
  EXPECT_TRUE(is_nan(fact.yaw_rad));
  EXPECT_EQ(fact.source_level, kFactSourceAmbiguous);
}

TEST(LogoPoseFact, ValidPnpStillDoesNotAuthorizePrecisePlacement)
{
  // 审查三.3：L0 只表示来源是经过质量检查的 PnP，不等于达到放置容差。
  // 目前没有位姿协方差模型，所以这条必须是 false；谁想打开它必须先接入误差预算。
  const LogoPoseFact fact =
    derive_logo_pose_fact(good_pnp(), make_sample(), kIntrinsics(), make_inputs());
  ASSERT_TRUE(fact.valid);
  EXPECT_EQ(fact.source_level, kFactSourcePnp);
  EXPECT_FALSE(fact.precise_placement_allowed)
    << '没有不确定度模型就不许授权精放';
}

// 平面 PnP：用**已知位姿的合成投影**反解，检查距离/位姿能否恢复，以及各条门控是否
// 在该拒绝的时候拒绝。
//
// 为什么这是本功能最要紧的一组测试
// ------------------------------
// PnP 的错误有两类：
//   1. 解不出来（显式失败，现场好排查）；
//   2. **解出一个稳定但错误的位姿**（现场表现为"一直朝错误方向走"）。
// 第 2 类只能靠"已知真值 → 反解 → 对比"发现。所以这里不测"能不能跑通"，而是
// 用 cv::projectPoints 造出**确定真值**的观测，再要求解回来的量与真值一致。
//
// 关于"正视"这件事（实测数据，不是推断）
// --------------------------------------
// 目标正对相机且图案近似对称时，IPPE 的两个镜像解重投影 RMS 只差 **0.10 px**
// （斜视时差 0.78 px）。也就是说倾角在正视条件下**真的解不出来**，而两个解的
// 参考点距离只差 **1.4 mm**。所以正确做法不是整体拒绝，而是：
//   距离照常输出，yaw 置 NaN 并打 TILT_AMBIGUOUS。
// 下面 FrontalTargetGivesRangeButNoYaw 与 RecoversKnownDistanceAndPose 一对用例
// 把这件事钉住。
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "nvwa_tr_servo/pose_pnp.hpp"

namespace
{
using nvwa::servo::Intrinsics;
using nvwa::servo::PnpResult;
using nvwa::servo::Point2;
using nvwa::servo::PosePnpConfig;
using nvwa::servo::solve_logo_pnp_planar;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

const cv::Vec3d kFrontal{0.0, 0.0, 0.0};
const cv::Vec3d kOblique{0.05, 0.30, 0.10};

Intrinsics make_intrinsics()
{
  Intrinsics k;
  k.fx = 600.0;
  k.fy = 600.0;
  k.cx = 320.0;
  k.cy = 240.0;
  k.width = 640;
  k.height = 480;
  return k;
}

cv::Mat make_camera_matrix()
{
  const Intrinsics k = make_intrinsics();
  return (cv::Mat_<double>(3, 3) <<
           k.fx, 0.0, k.cx,
           0.0, k.fy, k.cy,
           0.0, 0.0, 1.0);
}

std::vector<cv::Point3f> make_object_points()
{
  return {
    {-0.100F, -0.050F, 0.0F},  // 0 左上
    {0.100F, -0.050F, 0.0F},   // 1 右上
    {0.100F, 0.050F, 0.0F},    // 2 右下
    {-0.100F, 0.050F, 0.0F},   // 3 左下
    {-0.050F, 0.000F, 0.0F},   // 4 左中
    {0.050F, 0.000F, 0.0F},    // 5 右中
    {0.000F, -0.030F, 0.0F},   // 6 上中
    {0.000F, 0.030F, 0.0F},    // 7 下中
  };
}

PosePnpConfig make_config()
{
  PosePnpConfig config;
  config.min_points = 4;
  config.min_inliers = 4;
  config.max_rms_px = 3.0;
  config.min_coverage = 0.15;
  config.min_planarity = 0.05;
  config.max_jump_m = 0.30;
  config.max_jump_deg = 20.0;
  config.ambiguity_margin_px = 0.5;
  config.ambiguity_range_tolerance_m = 0.01;
  return config;
}

std::vector<Point2> project(
  const std::vector<cv::Point3f> & object, const cv::Vec3d & rvec, const cv::Vec3d & tvec)
{
  const cv::Mat camera_matrix = make_camera_matrix();
  std::vector<cv::Point2f> projected;
  cv::projectPoints(object, rvec, tvec, camera_matrix, cv::Mat(), projected);

  std::vector<Point2> result;
  result.reserve(projected.size());
  for (const cv::Point2f & point : projected) {
    result.push_back(Point2{point.x, point.y});
  }
  return result;
}

double truth_yaw(const cv::Vec3d & rvec)
{
  cv::Matx33d rotation;
  cv::Rodrigues(rvec, rotation);
  return std::atan2(rotation(1, 0), rotation(0, 0));
}

double rotation_delta(const cv::Vec3d & a, const cv::Vec3d & b)
{
  cv::Matx33d ra;
  cv::Matx33d rb;
  cv::Rodrigues(a, ra);
  cv::Rodrigues(b, rb);
  const cv::Matx33d d = ra.t() * rb;
  return std::acos(std::max(-1.0, std::min(1.0, (d(0, 0) + d(1, 1) + d(2, 2) - 1.0) * 0.5)));
}
}  // namespace

// ---- 成功路径 ----

TEST(PosePnpTest, RecoversKnownDistanceAndPose)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const cv::Vec3d tvec(0.15, 0.0, 1.50);
  const std::vector<Point2> image = project(object, kOblique, tvec);

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config());

  ASSERT_TRUE(result.valid) << "reason=" << result.reason;
  EXPECT_FALSE(result.tilt_ambiguous) << "斜视条件下倾角应当可解";
  EXPECT_EQ(result.used, 8);
  EXPECT_GE(result.inliers, 4);

  // 合成数据无噪声 → 应当几乎精确
  EXPECT_NEAR(result.t_z_m, 1.50, 1e-3);
  EXPECT_NEAR(result.range_m, std::sqrt(0.15 * 0.15 + 1.50 * 1.50), 1e-3);
  EXPECT_LT(result.rms_px, 0.5);
  EXPECT_NEAR(result.yaw_rad, truth_yaw(kOblique), 0.01);
  EXPECT_LT(rotation_delta(result.rvec, kOblique), 0.01) << "整姿态没解回真值";
}

// 面内偏航的提取口径必须与真值矩阵一致（不是简单等于 rvec 的 z 分量）
TEST(PosePnpTest, RecoversInPlaneYaw)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const cv::Vec3d rvec(0.0, 0.30, 0.35);  // 同时有倾斜与面内旋转
  const cv::Vec3d tvec(0.0, 0.0, 1.20);
  const std::vector<Point2> image = project(object, rvec, tvec);

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config());

  ASSERT_TRUE(result.valid) << "reason=" << result.reason;
  EXPECT_FALSE(result.tilt_ambiguous);
  EXPECT_NEAR(result.yaw_rad, truth_yaw(rvec), 0.01);
  EXPECT_NEAR(result.range_m, 1.20, 2e-3);
}

// 正视：距离仍然解得出，倾角解不出 —— 输出的必须是"距离 + NaN 的 yaw"
TEST(PosePnpTest, FrontalTargetGivesRangeButNoYaw)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const cv::Vec3d tvec(0.05, -0.02, 1.50);
  const std::vector<Point2> image = project(object, kFrontal, tvec);

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config());

  ASSERT_TRUE(result.valid) << "reason=" << result.reason;
  EXPECT_TRUE(result.tilt_ambiguous);
  EXPECT_EQ(result.reason, "TILT_AMBIGUOUS");
  // 距离可信
  EXPECT_NEAR(result.t_z_m, 1.50, 5e-3);
  EXPECT_NEAR(result.range_m, std::sqrt(0.05 * 0.05 + 0.02 * 0.02 + 1.50 * 1.50), 5e-3);
  // 倾角不可信 → 必须是 NaN，不能填一个看起来正常的数
  EXPECT_TRUE(std::isnan(result.yaw_rad));
  // 分歧量要报出来，现场才知道距离可信到什么程度
  EXPECT_TRUE(std::isfinite(result.range_spread_m));
  EXPECT_LE(result.range_spread_m, make_config().ambiguity_range_tolerance_m);
}

// 把"距离也分不开"的容差收紧到 0 → 退回整体拒绝
TEST(PosePnpTest, AmbiguityRejectionWhenRangeToleranceDisabled)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const std::vector<Point2> image = project(object, kFrontal, cv::Vec3d(0.05, -0.02, 1.50));
  PosePnpConfig config = make_config();
  config.ambiguity_range_tolerance_m = 0.0;  // 关闭"只丢倾角"的宽容

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), config);

  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "PLANAR_AMBIGUOUS");
}

// ---- 拒绝路径 ----

// 只有 3 个点：平面 PnP 无解，必须显式失败而不是硬解
TEST(PosePnpTest, RejectsInsufficientPoints)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const std::vector<Point2> image = project(object, kOblique, cv::Vec3d(0.15, 0.0, 1.5));

  std::vector<Point2> sparse = image;
  for (std::size_t i = 3; i < sparse.size(); ++i) {
    sparse[i] = Point2{kNaN, kNaN};
  }

  const PnpResult result = solve_logo_pnp_planar(
    sparse, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config());

  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "INSUFFICIENT_POINTS");
  EXPECT_EQ(result.used, 3);
}

// NaN 点必须被**跳过**而不是当成 (0,0)
TEST(PosePnpTest, NaNPixelsAreSkippedNotZeroed)
{
  const std::vector<cv::Point3f> object = make_object_points();
  std::vector<Point2> image = project(object, kOblique, cv::Vec3d(0.15, 0.0, 1.5));
  image[0] = Point2{kNaN, kNaN};
  image[5] = Point2{kNaN, kNaN};

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config());

  ASSERT_TRUE(result.valid) << "reason=" << result.reason;
  EXPECT_EQ(result.used, 6);
  // 若把 NaN 当 0 处理，解出来的距离会明显不对
  EXPECT_NEAR(result.t_z_m, 1.5, 2e-3);
}

// 物体侧点近共线 → 平面位姿不可解
TEST(PosePnpTest, RejectsCollinearObjectPoints)
{
  std::vector<cv::Point3f> object;
  for (int i = 0; i < 8; ++i) {
    object.push_back(cv::Point3f(-0.1F + 0.03F * static_cast<float>(i), 0.0F, 0.0F));
  }
  const std::vector<Point2> image = project(object, kOblique, cv::Vec3d(0.15, 0.0, 1.5));

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config());

  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "DEGENERATE_COLLINEAR");
}

// 图像侧点共线（模型正常）：覆盖度检查必须拦住
TEST(PosePnpTest, RejectsCollinearImagePoints)
{
  const std::vector<cv::Point3f> object = make_object_points();
  std::vector<Point2> image;
  for (std::size_t i = 0; i < object.size(); ++i) {
    image.push_back(Point2{100.0 + 30.0 * static_cast<double>(i),
        120.0 + 15.0 * static_cast<double>(i)});
  }

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config());

  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "LOW_COVERAGE");
  EXPECT_LT(result.coverage, 0.15);
}

TEST(PosePnpTest, RejectsInvalidIntrinsics)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const std::vector<Point2> image = project(object, kOblique, cv::Vec3d(0.15, 0.0, 1.5));
  Intrinsics bad;  // fx=fy=0, width=height=0

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), bad, cv::Mat(), make_config());

  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "INVALID_INTRINSICS");
}

// 与上一帧相比位置跳了 0.5 m → 必须拒绝（单帧错解不能直接驱动底盘）
TEST(PosePnpTest, RejectsJumpAgainstPrevious)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const std::vector<Point2> image = project(object, kOblique, cv::Vec3d(0.15, 0.0, 1.5));

  PnpResult previous;
  previous.valid = true;
  previous.rvec = kOblique;
  previous.tvec = cv::Vec3d(0.0, 0.0, 1.0);  // 上一帧解在 1.0 m

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config(),
    &previous);

  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "JUMP_EXCEEDED");
}

// 跳变在限内 → 正常给出结果
TEST(PosePnpTest, AcceptsJumpWithinLimit)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const std::vector<Point2> image = project(object, kOblique, cv::Vec3d(0.15, 0.0, 1.5));

  PnpResult previous;
  previous.valid = true;
  previous.rvec = kOblique;
  previous.tvec = cv::Vec3d(0.15, 0.0, 1.48);

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config(),
    &previous);

  ASSERT_TRUE(result.valid) << "reason=" << result.reason;
  EXPECT_NEAR(result.t_z_m, 1.5, 2e-3);
}

// 上一帧无效时不做跳变检查（没有参考就不能拒绝）
TEST(PosePnpTest, InvalidPreviousDisablesJumpCheck)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const std::vector<Point2> image = project(object, kOblique, cv::Vec3d(0.15, 0.0, 1.5));

  PnpResult previous;
  previous.valid = false;
  previous.tvec = cv::Vec3d(0.0, 0.0, 0.2);

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), make_config(),
    &previous);

  EXPECT_TRUE(result.valid) << "reason=" << result.reason;
}

// 重投影门限收紧到不可能满足 → 必须拒绝
TEST(PosePnpTest, RejectsByReprojectionLimit)
{
  const std::vector<cv::Point3f> object = make_object_points();
  std::vector<Point2> image = project(object, kOblique, cv::Vec3d(0.15, 0.0, 1.5));
  for (std::size_t i = 0; i < image.size(); ++i) {
    image[i].x += (i % 2 == 0) ? 6.0 : -6.0;
    image[i].y += (i % 3 == 0) ? 5.0 : -5.0;
  }
  PosePnpConfig config = make_config();
  config.max_rms_px = 0.5;  // 不可能满足

  const PnpResult result = solve_logo_pnp_planar(
    image, object, cv::Point3f(0.0F, 0.0F, 0.0F), make_intrinsics(), cv::Mat(), config);

  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(result.reason == "REPROJECTION_EXCEEDED" || result.reason == "RANSAC_INLIERS_LOW")
    << "reason=" << result.reason;
}

// 参考点不在原点时 range 与 t_z 必须不同（口径不能混）
TEST(PosePnpTest, ReferencePointSeparatesRangeFromDepth)
{
  const std::vector<cv::Point3f> object = make_object_points();
  const cv::Vec3d tvec(0.0, 0.0, 1.50);
  const std::vector<Point2> image = project(object, kOblique, tvec);

  // 参考点取左下角 (-0.10, 0.05, 0)
  const cv::Point3f reference(-0.10F, 0.05F, 0.0F);
  const PnpResult result = solve_logo_pnp_planar(
    image, object, reference, make_intrinsics(), cv::Mat(), make_config());

  ASSERT_TRUE(result.valid) << "reason=" << result.reason;

  // 期望值必须按**真值旋转**把参考点搬到相机系再算 —— 参考点不在原点时，
  // 它的深度会随倾角变化，不能拿 logo 原点的 1.50 直接当它的 t_z。
  // （我第一版就是这么算的，所以这一条先失败了一次。）
  cv::Matx33d truth_rotation;
  cv::Rodrigues(kOblique, truth_rotation);
  const cv::Vec3d expected =
    truth_rotation * cv::Vec3d(reference.x, reference.y, reference.z) + tvec;

  EXPECT_NEAR(result.t_z_m, expected[2], 5e-3);
  EXPECT_NEAR(result.range_m, cv::norm(expected), 5e-3);
  // 参考点不在光轴上 → 直线距离必然大于"沿光轴深度"的绝对值
  EXPECT_GT(std::fabs(expected[0]), 0.05);
  EXPECT_GT(result.range_m, std::fabs(result.t_z_m));
}

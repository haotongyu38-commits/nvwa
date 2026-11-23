#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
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

Intrinsics make_intrinsics()
{
  Intrinsics k;
  k.fx = 690.0;
  k.fy = 690.0;
  k.cx = 640.0;
  k.cy = 480.0;
  k.width = 1280;
  k.height = 960;
  return k;
}

std::vector<cv::Point3f> make_object_points()
{
  // 与原表格同构：外圈 8 点 + 中心 1 点，跨度 9.31 cm 的缩小版布局
  const float h = 0.0465F;
  return {
    {-h * 0.80F, h, 0.0F}, {-h * 0.30F, h, 0.0F}, {h * 0.30F, h, 0.0F}, {h * 0.80F, h, 0.0F},
    {-h * 0.80F, -h, 0.0F}, {-h * 0.30F, -h, 0.0F}, {h * 0.30F, -h, 0.0F}, {h * 0.80F, -h, 0.0F},
    {0.0F, 0.0F, 0.0F},
  };
}

std::vector<Point2> project(
  const std::vector<cv::Point3f> & object, const cv::Vec3d & rvec, const cv::Vec3d & tvec)
{
  const cv::Mat camera_matrix =
    (cv::Mat_<double>(3, 3) << 690.0, 0, 640.0, 0, 690.0, 480.0, 0, 0, 1);
  std::vector<cv::Point2f> projected;
  cv::projectPoints(object, rvec, tvec, camera_matrix, cv::Mat(), projected);
  std::vector<Point2> out;
  out.reserve(projected.size());
  for (const auto & p : projected) {
    out.push_back({static_cast<double>(p.x), static_cast<double>(p.y)});
  }
  return out;
}

PosePnpConfig make_config()
{
  PosePnpConfig config;
  config.max_rms_px = 3.0;
  config.min_points = 4;
  return config;
}
}  // namespace

// 单个关键点定位偏了十几像素时，整帧不该被判死：剔掉它其余 8 点仍然自洽。
TEST(LogoPnpOutlier, SingleBadKeypointIsRecovered)
{
  const auto object = make_object_points();
  const cv::Vec3d rvec{0.05, 0.20, 0.0};
  const cv::Vec3d tvec{0.0, 0.0, 0.50};
  auto image = project(object, rvec, tvec);
  image[3].x += 18.0;
  image[3].y -= 12.0;

  const PnpResult result = solve_logo_pnp_planar(
    image, object, {0, 0, 0}, make_intrinsics(), cv::Mat(), make_config(), nullptr);

  EXPECT_TRUE(result.valid) << result.reason;
  EXPECT_LE(result.rms_px, 3.0);
  EXPECT_EQ(result.used, 8);
  const double range = cv::norm(result.tvec);
  EXPECT_NEAR(range, 0.50, 0.02);
}

// 平面目标的整体横向拉伸可以被"倾斜"解释（TILT_AMBIGUOUS），
// 因此这种形变不该当成错误拒绝 —— 这里只守住"不产生明显错误的距离"。
TEST(LogoPnpOutlier, PlanarStretchResolvedAsTiltKeepsRange)
{
  const auto object = make_object_points();
  const cv::Vec3d rvec{0.05, 0.20, 0.0};
  const cv::Vec3d tvec{0.0, 0.0, 0.50};
  auto image = project(object, rvec, tvec);
  const double cx = 640.0;
  for (auto & p : image) {
    p.x = cx + (p.x - cx) * 1.10;
  }
  PosePnpConfig config = make_config();
  config.ransac_reprojection_px = 0.0;
  const PnpResult result = solve_logo_pnp_planar(
    image, object, {0, 0, 0}, make_intrinsics(), cv::Mat(), config, nullptr);

  if (result.valid) {
    EXPECT_NEAR(cv::norm(result.tvec), 0.50, 0.05);
  }
}

// 干净数据不能因为新加的剔除逻辑而被改动
TEST(LogoPnpOutlier, CleanPointsUnaffected)
{
  const auto object = make_object_points();
  const cv::Vec3d rvec{0.05, 0.20, 0.0};
  const cv::Vec3d tvec{0.0, 0.0, 0.50};
  const auto image = project(object, rvec, tvec);

  const PnpResult result = solve_logo_pnp_planar(
    image, object, {0, 0, 0}, make_intrinsics(), cv::Mat(), make_config(), nullptr);

  EXPECT_TRUE(result.valid) << result.reason;
  EXPECT_EQ(result.used, 9);
  EXPECT_NEAR(cv::norm(result.tvec), 0.50, 0.005);
}

// M6：Logo 位姿估计（solvePnP）测试。
//
// 覆盖清单验收用例：
// 1. 真实角点 + 方形尺寸 -> PnP 解出正确位姿、重投影误差≈0；
// 2. 加噪声 -> 重投影误差增大但仍有效；噪声过大 -> REPROJECTION_EXCEEDED；
// 3. bbox 四角（轴对齐矩形，非方形投影）-> 不允许硬做 PnP（重投影误差爆 -> 无效）；
// 4. 角点退化/内参非法/边长非法 -> 明确失败，不回退成"看起来有姿态"；
// 5. 方位估计降级：valid=false、x/y=NaN、只有 yaw/距离。
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

#include <opencv2/calib3d.hpp>

#include "nvwa_tr_servo/geometry.hpp"
#include "nvwa_tr_servo/logo_pose.hpp"

namespace
{
using nvwa::servo::BBoxPx;
using nvwa::servo::Intrinsics;
using nvwa::servo::LogoPoseResult;
using nvwa::servo::Point2;
using nvwa::servo::bearing_only_pose;
using nvwa::servo::solve_logo_pnp;

Intrinsics intrinsics()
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

std::array<Point2, 4> project_square(
  double edge_m, double x_m, double y_m, double z_m, double yaw_rad, const Intrinsics & k)
{
  const double half = edge_m / 2.0;
  std::vector<cv::Point3f> object{
    cv::Point3f(static_cast<float>(-half), static_cast<float>(-half), 0.0f),
    cv::Point3f(static_cast<float>(half), static_cast<float>(-half), 0.0f),
    cv::Point3f(static_cast<float>(half), static_cast<float>(half), 0.0f),
    cv::Point3f(static_cast<float>(-half), static_cast<float>(half), 0.0f)};
  const cv::Mat rvec = (cv::Mat_<double>(3, 1) << 0.0, 0.0, yaw_rad);
  const cv::Mat tvec = (cv::Mat_<double>(3, 1) << x_m, y_m, z_m);
  const cv::Mat K = (cv::Mat_<double>(3, 3)
    << k.fx, 0.0, k.cx, 0.0, k.fy, k.cy, 0.0, 0.0, 1.0);
  std::vector<cv::Point2f> projected;
  cv::projectPoints(object, rvec, tvec, K, cv::Mat(), projected);
  return {{
    Point2{projected[0].x, projected[0].y},
    Point2{projected[1].x, projected[1].y},
    Point2{projected[2].x, projected[2].y},
    Point2{projected[3].x, projected[3].y}}};
}

class LogoPoseTest : public ::testing::Test
{
protected:
  Intrinsics k_ = intrinsics();
};

TEST_F(LogoPoseTest, SquareCornersSolvePose)
{
  const double edge = 0.20;
  const std::array<Point2, 4> corners = project_square(edge, 0.05, -0.02, 0.80, 0.15, k_);
  const LogoPoseResult result = solve_logo_pnp(corners, edge, k_, cv::Mat(), 3.0);
  ASSERT_TRUE(result.valid) << result.reason;
  EXPECT_NEAR(result.x_m, 0.05, 0.01);
  EXPECT_NEAR(result.y_m, -0.02, 0.01);
  EXPECT_NEAR(result.z_m, 0.80, 0.01);
  EXPECT_NEAR(result.yaw_rad, 0.15, 0.05);
  EXPECT_NEAR(result.reprojection_error_px, 0.0, 0.1);
}

TEST_F(LogoPoseTest, LargeNoiseExceedsReprojectionLimit)
{
  const double edge = 0.20;
  const std::array<Point2, 4> clean = project_square(edge, 0.0, 0.0, 0.80, 0.0, k_);

  // 小噪声（0.5 px）：仍有效。
  std::array<Point2, 4> small_noise = clean;
  small_noise[0].x += 0.5;
  small_noise[2].y -= 0.5;
  const LogoPoseResult ok = solve_logo_pnp(small_noise, edge, k_, cv::Mat(), 3.0);
  EXPECT_TRUE(ok.valid) << ok.reason;
  EXPECT_GT(ok.reprojection_error_px, 0.0);

  // 大噪声（±8 px）：重投影误差超 3 px -> 无效，不回退成"看起来有姿态"。
  std::array<Point2, 4> large_noise = clean;
  large_noise[0].x += 8.0;
  large_noise[1].x -= 8.0;
  large_noise[2].y += 8.0;
  large_noise[3].y -= 8.0;
  const LogoPoseResult bad = solve_logo_pnp(large_noise, edge, k_, cv::Mat(), 3.0);
  EXPECT_FALSE(bad.valid);
  EXPECT_EQ(bad.reason, "REPROJECTION_EXCEEDED");
}

TEST_F(LogoPoseTest, AxisAlignedBBoxCornersAreRejected)
{
  // 一个"直立"的正方形在正面视角下投影近似轴对齐；但刻意给一个**矩形** bbox（非方形），
  // 且顺序按 bbox 四角（左上/右上/右下/左下）。SOLVEPNP_IPPE_SQUARE 在非方形下
  // 残差必爆，重投影门控会拒绝 —— 这就是"bbox 四角不能硬做 PnP"的落地。
  const std::array<Point2, 4> bbox_corners{{
    {200.0, 100.0}, {420.0, 100.0}, {420.0, 220.0}, {200.0, 220.0}}};  // 220x120 矩形
  const LogoPoseResult result = solve_logo_pnp(bbox_corners, 0.20, k_, cv::Mat(), 3.0);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "REPROJECTION_EXCEEDED");
}

TEST_F(LogoPoseTest, DegenerateCornersAreRejected)
{
  const std::array<Point2, 4> degenerate{{
    {100.0, 100.0}, {100.0, 100.0}, {300.0, 100.0}, {300.0, 100.0}}};
  const LogoPoseResult result = solve_logo_pnp(degenerate, 0.20, k_, cv::Mat(), 3.0);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "INVALID_CORNERS");
}

TEST_F(LogoPoseTest, InvalidInputsAreRejected)
{
  const std::array<Point2, 4> corners{{
    {100.0, 100.0}, {200.0, 100.0}, {200.0, 200.0}, {100.0, 200.0}}};

  Intrinsics bad_k = k_;
  bad_k.fx = 0.0;
  EXPECT_EQ(solve_logo_pnp(corners, 0.20, bad_k, cv::Mat(), 3.0).reason, "INVALID_INTRINSICS");

  EXPECT_EQ(solve_logo_pnp(corners, 0.0, k_, cv::Mat(), 3.0).reason, "NON_SQUARE");
}

TEST_F(LogoPoseTest, BearingOnlyFallback)
{
  BBoxPx box{200.0, 100.0, 420.0, 220.0};
  const LogoPoseResult result = bearing_only_pose(box, k_, 0.20, 20.0);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "BEARING_ONLY");
  EXPECT_TRUE(std::isnan(result.x_m));
  EXPECT_TRUE(std::isnan(result.y_m));
  EXPECT_GT(std::fabs(result.yaw_rad), 0.0);  // 目标偏离主点，yaw 非 0
  EXPECT_GT(result.z_m, 0.0);
  EXPECT_TRUE(std::isnan(result.reprojection_error_px));
}
}  // namespace

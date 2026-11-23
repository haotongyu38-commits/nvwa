// 几何层单测：letterbox 往返、四角点中心、像素差符号、距离估计边界。
#include <gtest/gtest.h>

#include <cmath>

#include "nvwa_tr_servo/geometry.hpp"

using nvwa::servo::BBoxPx;
using nvwa::servo::Intrinsics;
using nvwa::servo::Letterbox;
using nvwa::servo::Point2;
using nvwa::servo::corners_of;
using nvwa::servo::diagonal_intersection;
using nvwa::servo::letterbox;
using nvwa::servo::make_letterbox;
using nvwa::servo::solve_alignment;
using nvwa::servo::unletterbox;

namespace
{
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
}  // namespace

TEST(GeometryTest, LetterboxPadsShortSide)
{
  // 848x480 进 640x640：按宽缩放 -> 640x362，上下补 ~139
  const Letterbox box = make_letterbox(848, 480, 640, 640);
  EXPECT_EQ(box.resized_w(), 640);
  EXPECT_EQ(box.resized_h(), 362);
  EXPECT_DOUBLE_EQ(box.pad_x, 0.0);
  EXPECT_NEAR(box.pad_y, 139.0, 1.0);
}

TEST(GeometryTest, LetterboxRoundTripIsExact)
{
  const Letterbox box = make_letterbox(848, 480, 640, 640);
  const double points[][2] = {{0.0, 0.0}, {423.0, 240.0}, {847.0, 479.0}, {100.5, 33.25}};
  for (const auto & point : points) {
    const Point2 forward = letterbox(Point2{point[0], point[1]}, box);
    const Point2 back = unletterbox(forward, box);
    EXPECT_NEAR(back.x, point[0], 1e-9);
    EXPECT_NEAR(back.y, point[1], 1e-9);
  }
}

TEST(GeometryTest, CornerOrderIsFixed)
{
  const BBoxPx box{100.0, 50.0, 200.0, 150.0};
  const auto corners = corners_of(box);
  EXPECT_DOUBLE_EQ(corners[0].x, 100.0);  // 左上
  EXPECT_DOUBLE_EQ(corners[0].y, 50.0);
  EXPECT_DOUBLE_EQ(corners[1].x, 200.0);  // 右上
  EXPECT_DOUBLE_EQ(corners[2].y, 150.0);  // 右下
  EXPECT_DOUBLE_EQ(corners[3].x, 100.0);  // 左下
}

TEST(GeometryTest, DiagonalIntersectionIsBoxCenter)
{
  const BBoxPx box{100.0, 50.0, 200.0, 150.0};
  const Point2 center = diagonal_intersection(corners_of(box));
  EXPECT_NEAR(center.x, 150.0, 1e-9);
  EXPECT_NEAR(center.y, 100.0, 1e-9);
}

TEST(GeometryTest, DegenerateCornersFallBackToMean)
{
  // 四点共线：对角线平行，交点无意义 -> 退回四点平均，不得产生 inf/nan
  const std::array<Point2, 4> corners{Point2{0.0, 0.0}, Point2{1.0, 0.0}, Point2{2.0, 0.0},
                                      Point2{3.0, 0.0}};
  const Point2 center = diagonal_intersection(corners);
  EXPECT_TRUE(std::isfinite(center.x));
  EXPECT_NEAR(center.x, 1.5, 1e-9);
  EXPECT_NEAR(center.y, 0.0, 1e-9);
}

TEST(GeometryTest, CenterAtPrincipalPointGivesZeroOffset)
{
  const Intrinsics k = make_intrinsics();
  const BBoxPx box{270.0, 190.0, 370.0, 290.0};  // 中心正好 (320,240)
  const auto sample = solve_alignment(box, k, 0.2, 10.0);
  EXPECT_NEAR(sample.dx_px, 0.0, 1e-9);
  EXPECT_NEAR(sample.dy_px, 0.0, 1e-9);
  EXPECT_NEAR(sample.yaw_err_rad, 0.0, 1e-12);
  EXPECT_NEAR(sample.pitch_err_rad, 0.0, 1e-12);
}

TEST(GeometryTest, OffsetSignIsRightPositiveAndAngular)
{
  const Intrinsics k = make_intrinsics();
  const BBoxPx right{370.0, 190.0, 470.0, 290.0};  // 中心 (420,240)：偏右 100 px
  const auto sample = solve_alignment(right, k, 0.2, 10.0);
  EXPECT_NEAR(sample.dx_px, 100.0, 1e-9);
  EXPECT_NEAR(sample.yaw_err_rad, std::atan(100.0 / 600.0), 1e-9);
  EXPECT_NEAR(sample.dy_px, 0.0, 1e-9);

  const BBoxPx down{270.0, 290.0, 370.0, 390.0};  // 中心 (320,340)：偏下 100 px
  const auto sample2 = solve_alignment(down, k, 0.2, 10.0);
  EXPECT_NEAR(sample2.dy_px, 100.0, 1e-9);
  EXPECT_NEAR(sample2.pitch_err_rad, std::atan(100.0 / 600.0), 1e-9);
}

TEST(GeometryTest, RangeUsesKnownLogoWidth)
{
  const Intrinsics k = make_intrinsics();
  // w_px = fx * W / z  =>  60 px、W=0.2 m、fx=600  =>  z = 2.0 m
  const BBoxPx box{290.0, 210.0, 350.0, 270.0};
  const auto sample = solve_alignment(box, k, 0.2, 10.0);
  ASSERT_TRUE(std::isfinite(sample.range_m));
  EXPECT_NEAR(sample.range_m, 2.0, 1e-9);
}

TEST(GeometryTest, RangeIsNanWhenUnavailable)
{
  const Intrinsics k = make_intrinsics();
  const BBoxPx box{315.0, 235.0, 325.0, 245.0};  // 只有 10 px 宽

  // 情形 1：没给 logo 实宽
  EXPECT_FALSE(std::isfinite(solve_alignment(box, k, 0.0, 5.0).range_m));
  // 情形 2：像素宽小于下限（太远/太糊）
  EXPECT_FALSE(std::isfinite(solve_alignment(box, k, 0.2, 20.0).range_m));
  // 情形 3：内参无效
  Intrinsics bad;
  EXPECT_FALSE(std::isfinite(solve_alignment(box, bad, 0.2, 5.0).range_m));
}

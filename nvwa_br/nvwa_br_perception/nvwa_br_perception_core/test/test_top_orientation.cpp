// M4：塔顶混色方向测试。
//
// 覆盖：
// 1. 红蓝区域质心之差 → 红→蓝水平方向；
// 2. 拓扑符号 +1/-1 → 纯红/纯蓝法向正确，翻转轴经 Rodrigues 回代验证；
// 3. 未实物校验（sign=0）→ TOPOLOGY_UNCALIBRATED，禁止翻转；
// 4. 镜像/180° 歧义（红蓝对调）→ 符号反号，纯红法向随之翻转；
// 5. 红蓝质心过近 / 方向退化 → RED_BLUE_UNOBSERVABLE（不猜）。
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/top_orientation.hpp"

namespace
{
using nvwa::facts::TeamColor;
using nvwa::facts::TopOrientation;
using nvwa::facts::Vec3;
using nvwa::perception::estimate_red_blue_direction;
using nvwa::perception::infer_top_orientation;

class TopOrientationTest : public ::testing::Test
{
protected:
  nvwa::facts::config::TopOrientationConfig config_;
};

TEST_F(TopOrientationTest, RedBlueDirectionIsHorizontal)
{
  std::vector<Vec3> red;
  std::vector<Vec3> blue;
  for (int i = 0; i < 30; ++i) {
    red.push_back(Vec3{-0.1, 0.0, 0.0 + i * 0.001});
    blue.push_back(Vec3{0.1, 0.0, 0.0 + i * 0.001});
  }
  const auto direction = estimate_red_blue_direction(red, blue, config_);
  ASSERT_TRUE(direction.has_value());
  EXPECT_NEAR(direction->x, 1.0, 1e-6);
  EXPECT_NEAR(direction->y, 0.0, 1e-6);
  EXPECT_NEAR(direction->z, 0.0, 1e-6);
}

TEST_F(TopOrientationTest, SignPlusOneInfersPureNormalsAndFlip)
{
  config_.pure_red_normal_sign = 1;
  const Vec3 mixed_normal{0.0, 0.0, 1.0};
  const Vec3 direction{1.0, 0.0, 0.0};  // 红→蓝 = +X

  const TopOrientation result = infer_top_orientation(
    mixed_normal, direction, config_, TeamColor::RED);
  ASSERT_TRUE(result.orientation_valid) << result.reason;
  EXPECT_NEAR(result.red_pure_normal.x, 1.0, 1e-6);
  EXPECT_NEAR(result.blue_pure_normal.x, -1.0, 1e-6);
  ASSERT_TRUE(result.flip_plan_valid);
  // 翻转轴水平、绕它 +90° 能把纯红法向转到 +Z。
  EXPECT_NEAR(result.flip_axis.z, 0.0, 1e-6);
  const Vec3 rotated = nvwa::facts::geometry::rotate_about_axis(
    result.red_pure_normal, result.flip_axis, result.flip_angle_deg);
  EXPECT_LT(rotated.angle_to_deg(nvwa::facts::Z_AXIS), config_.flip_tolerance_deg);
}

TEST_F(TopOrientationTest, SignMinusOneFlipsRedNormal)
{
  config_.pure_red_normal_sign = -1;
  const Vec3 mixed_normal{0.0, 0.0, 1.0};
  const Vec3 direction{1.0, 0.0, 0.0};

  const TopOrientation result = infer_top_orientation(
    mixed_normal, direction, config_, TeamColor::RED);
  ASSERT_TRUE(result.orientation_valid) << result.reason;
  EXPECT_NEAR(result.red_pure_normal.x, -1.0, 1e-6);
  EXPECT_NEAR(result.blue_pure_normal.x, 1.0, 1e-6);
}

TEST_F(TopOrientationTest, UncalibratedTopologyIsUnknown)
{
  config_.pure_red_normal_sign = 0;  // 默认
  const Vec3 mixed_normal{0.0, 0.0, 1.0};
  const Vec3 direction{1.0, 0.0, 0.0};

  const TopOrientation result = infer_top_orientation(
    mixed_normal, direction, config_, TeamColor::RED);
  EXPECT_FALSE(result.orientation_valid);
  EXPECT_EQ(result.reason, "TOPOLOGY_UNCALIBRATED");
  EXPECT_FALSE(result.flip_plan_valid);
}

TEST_F(TopOrientationTest, MissingDirectionIsUnknown)
{
  config_.pure_red_normal_sign = 1;
  const TopOrientation result = infer_top_orientation(
    Vec3{0.0, 0.0, 1.0}, std::nullopt, config_, TeamColor::RED);
  EXPECT_FALSE(result.orientation_valid);
  EXPECT_EQ(result.reason, "RED_BLUE_UNOBSERVABLE");
}

TEST_F(TopOrientationTest, DegenerateRedBlueSeparationIsUnknown)
{
  std::vector<Vec3> red;
  std::vector<Vec3> blue;
  for (int i = 0; i < 20; ++i) {
    // 红蓝质心几乎重合（分离 < min_red_blue_separation_m）
    red.push_back(Vec3{0.0, 0.0, i * 0.001});
    blue.push_back(Vec3{0.001, 0.0, i * 0.001});
  }
  const auto direction = estimate_red_blue_direction(red, blue, config_);
  EXPECT_FALSE(direction.has_value());
}

TEST_F(TopOrientationTest, PitchDegenerateDirectionIsUnknown)
{
  std::vector<Vec3> red;
  std::vector<Vec3> blue;
  for (int i = 0; i < 20; ++i) {
    red.push_back(Vec3{0.0, 0.0, 0.0});
    blue.push_back(Vec3{0.0, 0.0, 0.1});  // 红→蓝几乎竖直
  }
  const auto direction = estimate_red_blue_direction(red, blue, config_);
  EXPECT_FALSE(direction.has_value());
}

TEST_F(TopOrientationTest, BlueTargetFlipsBlueNormalUp)
{
  config_.pure_red_normal_sign = 1;
  const Vec3 mixed_normal{0.0, 0.0, 1.0};
  const Vec3 direction{1.0, 0.0, 0.0};
  const TopOrientation result = infer_top_orientation(
    mixed_normal, direction, config_, TeamColor::BLUE);
  ASSERT_TRUE(result.orientation_valid) << result.reason;
  ASSERT_TRUE(result.flip_plan_valid);
  const Vec3 rotated = nvwa::facts::geometry::rotate_about_axis(
    result.blue_pure_normal, result.flip_axis, result.flip_angle_deg);
  EXPECT_LT(rotated.angle_to_deg(nvwa::facts::Z_AXIS), config_.flip_tolerance_deg);
}
}  // namespace

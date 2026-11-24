// 重定位点云过滤的回归测试（A05）。
//
// 这些用例守的是**一条安全边界**：过滤只能删"确定不该进配准"的点。
// 一旦参数或平台高度出错导致删掉了有效结构，定位会安静地退化
// （GICP 收敛、残差还很低，但位姿是错的），这在赛场上极难发现。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "relocalization_cloud_filter/cloud_filter.hpp"

using nvwa::relocalization::Cloud;
using nvwa::relocalization::FilterParams;
using nvwa::relocalization::PointT;
using nvwa::relocalization::filterCloud;
using nvwa::relocalization::validateParams;

namespace
{

void addPoint(Cloud & cloud, float x, float y, float z, float i = 0.0f)
{
  PointT p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.intensity = i;
  cloud.push_back(p);
}

std::size_t removedTotal(const nvwa::relocalization::FilterStats & s)
{
  return s.removed_non_finite + s.removed_self + s.removed_height + s.removed_range;
}

}  // namespace

TEST(CloudFilter, RemovesNonFinitePoints)
{
  Cloud cloud;
  addPoint(cloud, 5.0f, 0.0f, 1.0f);
  addPoint(cloud, std::numeric_limits<float>::quiet_NaN(), 0.0f, 1.0f);
  addPoint(cloud, 0.0f, std::numeric_limits<float>::infinity(), 1.0f);
  addPoint(cloud, 5.0f, 5.0f, 1.0f);

  FilterParams params;  // 自车半径默认 0.35，本用例点都在外面
  const auto result = filterCloud(cloud, params, 0.0);

  EXPECT_EQ(result.stats.removed_non_finite, 2u);
  EXPECT_EQ(result.cloud->size(), 2u);
  for (const auto & p : result.cloud->points) {
    EXPECT_TRUE(std::isfinite(p.x));
    EXPECT_TRUE(std::isfinite(p.y));
    EXPECT_TRUE(std::isfinite(p.z));
  }
}

TEST(CloudFilter, RemovesSelfPointsInsideRadius)
{
  Cloud cloud;
  addPoint(cloud, 0.1f, 0.0f, 0.0f);   // 半径 0.1 < 0.35
  addPoint(cloud, 0.0f, 0.0f, 0.3f);   // 半径 0.3 < 0.35
  addPoint(cloud, 3.0f, 0.0f, 0.0f);   // 半径 3.0

  FilterParams params;
  const auto result = filterCloud(cloud, params, 0.0);

  EXPECT_EQ(result.stats.removed_self, 2u);
  ASSERT_EQ(result.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(result.cloud->points[0].x, 3.0f);
}

TEST(CloudFilter, SelfCenterFollowsRobotInGravityFrame)
{
  // 点云已经在 odom 系：机器人在 (10, 5, 0)，自车点云在 (10,5,0) 附近，
  // 场地结构在 (3,1,0)。若仍按原点算半径，会删掉场地、留下机器人自己。
  Cloud cloud;
  addPoint(cloud, 10.0f, 5.0f, 0.1f);   // 自车
  addPoint(cloud, 3.0f, 1.0f, 0.0f);    // 场地

  FilterParams params;
  params.self_radius_m = 0.5;
  params.self_center = {{10.0, 5.0, 0.0}};

  const auto result = filterCloud(cloud, params, 0.0);
  EXPECT_EQ(result.stats.removed_self, 1u);
  ASSERT_EQ(result.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(result.cloud->points[0].x, 3.0f);
}

TEST(CloudFilter, RemovesCeilingAndFloorRelativeToPlatform)
{
  Cloud cloud;
  addPoint(cloud, 4.0f, 0.0f, 0.10f);   // 平台上方 0.1 m：保留
  addPoint(cloud, 4.0f, 0.0f, 2.50f);   // 平台上方 2.5 m：天花板
  addPoint(cloud, 4.0f, 0.0f, -0.80f);  // 平台下方 0.8 m：地面

  FilterParams params;
  params.ceiling_height_m = 2.0;  // 平台顶面以上 2 m 算天花板
  params.floor_cut_m = 0.5;       // 平台顶面以下 0.5 m 算地面

  const auto result = filterCloud(cloud, params, 0.0);

  EXPECT_EQ(result.stats.removed_height, 2u);
  ASSERT_EQ(result.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(result.cloud->points[0].z, 0.10f);
  EXPECT_TRUE(result.stats.ceiling_filter_active);
}

TEST(CloudFilter, KeepsUpperLevelStructureWhenStandingOnUpperPlatform)
{
  // 同一片点云：站在 0.5 m 平台上时，0.6~2.4 m 的结构都是"有效场地"，
  // 一个都不许删。这条用例守的是多层场地的基本正确性。
  Cloud cloud;
  for (float z : {0.6f, 1.2f, 1.8f, 2.4f}) {
    addPoint(cloud, 3.0f, 1.0f, z);
  }

  FilterParams params;
  params.ceiling_height_m = 2.0;
  params.floor_cut_m = 0.5;

  const auto result = filterCloud(cloud, params, 0.5);
  EXPECT_EQ(result.stats.removed_height, 0u);
  EXPECT_EQ(result.cloud->size(), 4u);
}

TEST(CloudFilter, AbsoluteCeilingWouldLoseUpperPlatform)
{
  // 反向对照：如果平台高度用错（把 0.5 m 平台当成地面），上层结构会被当天花板删掉。
  // 这不是期望行为，而是记录"平台高度必须可信"这个前提的代价。
  Cloud cloud;
  addPoint(cloud, 3.0f, 1.0f, 2.4f);

  FilterParams params;
  params.ceiling_height_m = 2.0;

  const auto result = filterCloud(cloud, params, 0.0);
  EXPECT_EQ(result.stats.removed_height, 1u);
  EXPECT_TRUE(result.cloud->empty());
}

TEST(CloudFilter, InvalidPlatformHeightDisablesHeightFiltering)
{
  Cloud cloud;
  addPoint(cloud, 4.0f, 0.0f, 5.0f);  // 看起来像天花板

  FilterParams params;
  params.ceiling_height_m = 2.0;

  const auto result = filterCloud(cloud, params, std::numeric_limits<double>::quiet_NaN());

  // 平台高度不可信时宁可不删：删错结构比留着天花板更糟
  EXPECT_TRUE(result.stats.platform_z_invalid);
  EXPECT_FALSE(result.stats.ceiling_filter_active);
  EXPECT_EQ(result.stats.removed_height, 0u);
  EXPECT_EQ(result.cloud->size(), 1u);
}

TEST(CloudFilter, DisabledCeilingKeepsPointsAbove)
{
  Cloud cloud;
  addPoint(cloud, 4.0f, 0.0f, 30.0f);

  FilterParams params;  // ceiling_height_m = 0 -> 关闭
  const auto result = filterCloud(cloud, params, 0.0);

  EXPECT_FALSE(result.stats.ceiling_filter_active);
  EXPECT_EQ(result.cloud->size(), 1u);
}

TEST(CloudFilter, MaxRangeRemovesFarPoints)
{
  Cloud cloud;
  addPoint(cloud, 1.0f, 0.0f, 0.0f);
  addPoint(cloud, 60.0f, 0.0f, 0.0f);

  FilterParams params;
  params.max_range_m = 50.0;

  const auto result = filterCloud(cloud, params, 0.0);
  EXPECT_EQ(result.stats.removed_range, 1u);
  EXPECT_EQ(result.cloud->size(), 1u);
}

TEST(CloudFilter, VoxelDownsamplesAndKeepsSingleRepresentativePoint)
{
  Cloud cloud;
  for (int i = 0; i < 10; ++i) {
    addPoint(cloud, 5.0f + 0.001f * static_cast<float>(i), 0.0f, 0.0f);
  }

  FilterParams params;
  params.voxel_size_m = 0.1;

  const auto result = filterCloud(cloud, params, 0.0);
  EXPECT_EQ(result.cloud->size(), 1u);
  EXPECT_NEAR(result.cloud->points[0].x, 5.0f, 0.1f);
}

TEST(CloudFilter, StatsAccountForEveryInputPoint)
{
  Cloud cloud;
  addPoint(cloud, std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f);  // non-finite
  addPoint(cloud, 0.0f, 0.0f, 0.0f);                                    // self
  addPoint(cloud, 4.0f, 0.0f, 9.0f);                                    // ceiling
  addPoint(cloud, 100.0f, 0.0f, 0.0f);                                  // range
  addPoint(cloud, 4.0f, 0.0f, 1.0f);                                    // keep

  FilterParams params;
  params.ceiling_height_m = 2.0;
  params.max_range_m = 50.0;

  const auto result = filterCloud(cloud, params, 0.0);

  // 统计必须自洽，否则诊断会骗人
  EXPECT_EQ(
    result.stats.input_points,
    result.stats.output_points + removedTotal(result.stats));
  EXPECT_EQ(result.stats.input_points, 5u);
  EXPECT_EQ(result.stats.output_points, 1u);
}

TEST(CloudFilter, ValidateParamsRejectsDangerousValues)
{
  FilterParams ok;
  ok.ceiling_height_m = 1.5;
  ok.floor_cut_m = 0.3;
  ok.self_radius_m = 0.4;
  ok.voxel_size_m = 0.05;
  ok.max_range_m = 40.0;
  EXPECT_TRUE(validateParams(ok).empty());

  FilterParams huge_self;
  huge_self.self_radius_m = 5.0;  // 会把整片场地删掉
  EXPECT_FALSE(validateParams(huge_self).empty());

  FilterParams huge_voxel;
  huge_voxel.voxel_size_m = 1.0;  // 配准失去细节
  EXPECT_FALSE(validateParams(huge_voxel).empty());

  FilterParams negative;
  negative.ceiling_height_m = -1.0;
  EXPECT_FALSE(validateParams(negative).empty());

  FilterParams nan_param;
  nan_param.floor_cut_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validateParams(nan_param).empty());
}

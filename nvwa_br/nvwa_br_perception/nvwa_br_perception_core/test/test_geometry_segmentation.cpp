// 局部 RGB-D 实例分割的回归测试。
//
// 这些用例对应的都是**现场真实会发生的场景**，不是"为了让测试通过而造的输入"：
// 红色横幅（同色大背景）、桌面（与件同色的支撑面）、两个挨着的同色件、
// 深度缺失、稀疏噪声。每一个用例都钉住一条"不许把颜色当方块"的底线。
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "nvwa_br_perception_core/geometry_segmentation.hpp"

namespace
{

using nvwa::perception::SegmentationInput;
using nvwa::perception::SegmentationResult;
using nvwa::perception::SegmentState;
using nvwa::perception::segment_rgbd_instances;

constexpr int kW = 120;
constexpr int kH = 100;

struct Scene {
  nvwa::perception::DepthImage depth;
  nvwa::perception::ColorComponentMask mask;

  // 深度按**毫米**写入（unit_scale=0.001），与 Azure Kinect 的 16UC1 一致。
  void set_depth_mm(int u, int v, double mm)
  {
    depth.values[static_cast<std::size_t>(v) * kW + static_cast<std::size_t>(u)] =
      static_cast<float>(mm);
  }
  void fill_depth_mm(int x0, int y0, int x1, int y1, double mm)
  {
    for (int v = y0; v <= y1; ++v) {
      for (int u = x0; u <= x1; ++u) {
        set_depth_mm(u, v, mm);
      }
    }
  }
  void fill_mask(int x0, int y0, int x1, int y1)
  {
    for (int v = y0; v <= y1; ++v) {
      for (int u = x0; u <= x1; ++u) {
        mask.data[static_cast<std::size_t>(v) * kW + static_cast<std::size_t>(u)] = 1;
      }
    }
  }
  void clear_depth(int x0, int y0, int x1, int y1) { fill_depth_mm(x0, y0, x1, y1, 0.0); }
};

Scene make_scene(double background_mm = 0.0)
{
  Scene scene;
  scene.depth.width = kW;
  scene.depth.height = kH;
  scene.depth.values.assign(static_cast<std::size_t>(kW) * kH, static_cast<float>(background_mm));
  scene.mask.x0 = 0;
  scene.mask.y0 = 0;
  scene.mask.width = kW;
  scene.mask.height = kH;
  scene.mask.data.assign(static_cast<std::size_t>(kW) * kH, 0);
  return scene;
}

SegmentationInput make_input(const Scene & scene)
{
  SegmentationInput input;
  input.depth = &scene.depth;
  input.mask = &scene.mask;
  input.intrinsics.fx = 500.0;
  input.intrinsics.fy = 500.0;
  input.intrinsics.cx = kW / 2.0;
  input.intrinsics.cy = kH / 2.0;
  input.intrinsics.width = kW;
  input.intrinsics.height = kH;
  input.bbox = {{0, 0, kW - 1, kH - 1}};
  input.min_range_m = 0.15;
  input.max_range_m = 1.50;
  input.min_points = 60;
  return input;
}

}  // namespace

// ---------------------------------------------------------------------------
// 核心要求：同色但不同深度的区域必须拆成不同实例。
// 现场对应"红色横幅在 3 m 外的墙上，前方 0.5 m 有一个红件"。
// ---------------------------------------------------------------------------
TEST(GeometrySegmentation, SameColorDifferentDepthSplitsInstances)
{
  Scene scene;
  scene = make_scene(0.0);
  // 近处方块：0.50 m
  scene.fill_depth_mm(20, 20, 39, 39, 500.0);
  scene.fill_mask(20, 20, 39, 39);
  // 远处横幅：0.90 m，同一颜色
  scene.fill_depth_mm(70, 40, 99, 69, 900.0);
  scene.fill_mask(70, 40, 99, 69);

  const SegmentationResult result = segment_rgbd_instances(make_input(scene));

  ASSERT_EQ(result.objects.size(), 2U);
  EXPECT_TRUE(result.split_by_depth());
  EXPECT_EQ(result.usable_objects(), 2);
  // 大块在前：30x30 的远处横幅点数多于 20x20 的近处方块。
  EXPECT_NEAR(result.objects[0].depth_median_m, 0.9, 0.02);
  EXPECT_NEAR(result.objects[1].depth_median_m, 0.5, 0.02);
  // 两个实例的 bbox 不许互相覆盖对方的像素：切分必须是真的很干净。
  EXPECT_EQ(result.objects[0].pixel_bbox[2], 99);
  EXPECT_EQ(result.objects[1].pixel_bbox[3], 39);
}

// ---------------------------------------------------------------------------
// 深度边界必须切断前景与背景，即使颜色把它们连成一片。
// ---------------------------------------------------------------------------
TEST(GeometrySegmentation, DepthEdgeSeparatesForegroundBackground)
{
  Scene scene = make_scene(0.0);
  // 一整块颜色（左半 + 右半都在 mask 里），但深度在中间跳了 200 mm。
  scene.fill_mask(30, 30, 69, 69);
  scene.fill_depth_mm(30, 30, 49, 69, 500.0);  // 前景
  scene.fill_depth_mm(50, 30, 69, 69, 700.0);  // 背景

  const SegmentationResult result = segment_rgbd_instances(make_input(scene));

  ASSERT_EQ(result.objects.size(), 2U);
  for (const auto & object : result.objects) {
    // 每个实例内部深度必须**单一**：不许一个实例跨越 200 mm 的跳变。
    EXPECT_LT(object.depth_max_m - object.depth_min_m, 0.041);
    // 且每个实例只能覆盖自己那一半的列。
    const bool left = object.pixel_bbox[2] <= 49;
    const bool right = object.pixel_bbox[0] >= 50;
    EXPECT_TRUE(left || right) << "实例跨越了深度跳变：" << object.pixel_bbox[0] << "-"
                               << object.pixel_bbox[2];
  }
}

// ---------------------------------------------------------------------------
// 反投影必须用真实内参。用错了会得到"缩放过"的几何——看起来像物体，尺寸全错。
// ---------------------------------------------------------------------------
TEST(GeometrySegmentation, ReprojectionUsesCameraIntrinsics)
{
  Scene scene = make_scene(0.0);
  scene.fill_depth_mm(40, 30, 79, 69, 600.0);
  scene.fill_mask(40, 30, 79, 69);
  const SegmentationInput input = make_input(scene);

  const SegmentationResult result = segment_rgbd_instances(input);
  ASSERT_EQ(result.objects.size(), 1U);
  ASSERT_FALSE(result.objects[0].points.empty());

  for (const auto & sample : result.objects[0].points) {
    const double expected_x = (sample.u - input.intrinsics.cx) * sample.depth_m / input.intrinsics.fx;
    const double expected_y = (sample.v - input.intrinsics.cy) * sample.depth_m / input.intrinsics.fy;
    EXPECT_NEAR(sample.point.x, expected_x, 1e-9);
    EXPECT_NEAR(sample.point.y, expected_y, 1e-9);
    EXPECT_NEAR(sample.point.z, 0.6, 1e-9);
  }
  // 平面在 0.6 m：横向跨度应当等于 像素跨度 * z / fx = 40 * 0.6 / 500 = 48 mm。
  EXPECT_NEAR(result.objects[0].depth_max_m - result.objects[0].depth_min_m, 0.0, 1e-9);
}

// ---------------------------------------------------------------------------
// 没有有效深度就不许产出实例。这是"看不见就说看不见"的第一道闸门。
// ---------------------------------------------------------------------------
TEST(GeometrySegmentation, NoValidDepthProducesNoInstance)
{
  Scene scene = make_scene(0.0);  // 全 0 = 无深度
  scene.fill_mask(20, 20, 79, 79);

  const SegmentationResult result = segment_rgbd_instances(make_input(scene));

  EXPECT_TRUE(result.objects.empty());
  EXPECT_EQ(result.status, "NO_SEED");
  EXPECT_EQ(result.usable_objects(), 0);
}

// ---------------------------------------------------------------------------
// 稀疏噪声不许凑成实例：颜色命中点散落全图时，绝不能因为"总点数够多"就当成一块。
// ---------------------------------------------------------------------------
TEST(GeometrySegmentation, SparseNoiseDoesNotFormInstance)
{
  Scene scene = make_scene(0.0);
  // 每隔 10 px 一个孤立命中点，彼此被无效深度隔开 —— 每个连通块只有 1 个点。
  for (int v = 10; v < kH - 10; v += 10) {
    for (int u = 10; u < kW - 10; u += 10) {
      scene.set_depth_mm(u, v, 500.0);
      scene.fill_mask(u, v, u, v);
    }
  }

  const SegmentationResult result = segment_rgbd_instances(make_input(scene));

  // 关键断言：**没有任何一个实例可用**。噪声块可以留下来当诊断依据，
  // 但绝不能被下游当成"一个件"。
  EXPECT_EQ(result.usable_objects(), 0)
    << "稀疏噪声被当成了 " << result.usable_objects() << " 个可用实例";
  EXPECT_EQ(result.status, "NO_INSTANCE");
  for (const auto & object : result.objects) {
    EXPECT_FALSE(object.usable());
    EXPECT_EQ(object.state, SegmentState::INSUFFICIENT_DEPTH);
    EXPECT_LT(object.point_count(), 60U);
  }
  // 诊断信息必须保留：看见了颜色命中，只是没通过几何。丢掉它就等于"不知道为什么没结果"。
  EXPECT_GT(result.color_hit_pixels, 0);
}

// ---------------------------------------------------------------------------
// 连进背景（深度跨度像桌面一样大）必须判 BACKGROUND_CONNECTED，不许硬拟合成方块。
// ---------------------------------------------------------------------------
TEST(GeometrySegmentation, LargeBackgroundRemainsRejected)
{
  Scene scene = make_scene(0.0);
  // 一个连续斜坡：从 0.40 m 缓慢走到 0.90 m，相邻像素只差 2 mm，永远不会触发跳变。
  for (int v = 10; v < 90; ++v) {
    const double mm = 400.0 + (v - 10) * 6.25;  // 10..89 -> 400..893 mm
    scene.fill_depth_mm(10, v, 109, v, mm);
    scene.fill_mask(10, v, 109, v);
  }

  const SegmentationResult result = segment_rgbd_instances(make_input(scene));

  ASSERT_EQ(result.objects.size(), 1U);
  EXPECT_EQ(result.objects[0].state, SegmentState::BACKGROUND_CONNECTED);
  EXPECT_FALSE(result.objects[0].usable()) << "背景被当成了可用几何";
  EXPECT_EQ(result.usable_objects(), 0);
}

// ---------------------------------------------------------------------------
// 没有颜色种子（例如颜色模型没命中）时不许凭空做几何。
// 几何优先提案是**另一个模块**的事，不能在这里偷偷实现。
// ---------------------------------------------------------------------------
TEST(GeometrySegmentation, NoMaskMeansNoSeed)
{
  Scene scene = make_scene(0.0);
  scene.fill_depth_mm(40, 30, 79, 69, 600.0);

  SegmentationInput input = make_input(scene);
  input.mask = nullptr;

  const SegmentationResult result = segment_rgbd_instances(input);

  EXPECT_EQ(result.status, "NO_SEED");
  EXPECT_TRUE(result.objects.empty());
}

// ---------------------------------------------------------------------------
// 正常单个方块：必须给出 SEGMENTED，并且深度/跨度都是真实观测值。
// 这个用例同时是"别的用例不是靠全判失败来通过的"的反证。
// ---------------------------------------------------------------------------
TEST(GeometrySegmentation, RealBlockNotDiscardedByOverstrictGrowthRule)
{
  Scene scene = make_scene(0.0);
  // 一块正对相机的平面，0.65 m，40x40 px。
  scene.fill_depth_mm(40, 30, 79, 69, 650.0);
  scene.fill_mask(40, 30, 79, 69);

  const SegmentationResult result = segment_rgbd_instances(make_input(scene));

  ASSERT_EQ(result.objects.size(), 1U);
  const auto & object = result.objects[0];
  EXPECT_EQ(object.state, SegmentState::SEGMENTED);
  EXPECT_TRUE(object.usable());
  EXPECT_EQ(object.instance_id, 0);
  EXPECT_EQ(object.point_count(), 40U * 40U);
  EXPECT_EQ(object.color_hit_count, static_cast<int>(object.point_count()));
  EXPECT_NEAR(object.depth_median_m, 0.65, 1e-6);
  EXPECT_EQ(result.status, "OK");
  // 40 px 在 0.65 m / fx=500 下约 52 mm 宽：跨度必须是这个量级，不能是 0 也不能是 1 m。
  EXPECT_GT(object.extent_m, 0.05);
  EXPECT_LT(object.extent_m, 0.12);
}

TEST(GeometrySegmentation, InstanceAlwaysInsideExpandedRoi)
{
  Scene scene = make_scene(0.0);
  // ROI 故意放在画面右下方，宽高都小于其全图起点。旧实现把 roi_w/roi_h
  // 当成全图 min_u/min_v，正是在这种布局下制造跨 ROI 的伪大框。
  scene.fill_depth_mm(80, 60, 99, 79, 650.0);
  scene.fill_mask(80, 60, 99, 79);
  SegmentationInput input = make_input(scene);
  input.bbox = {{75, 55, 105, 85}};

  const SegmentationResult result = segment_rgbd_instances(input);

  ASSERT_EQ(result.objects.size(), 1U);
  EXPECT_EQ(result.status, "OK");
  EXPECT_EQ(result.objects[0].pixel_bbox, (std::array<int, 4>{{80, 60, 99, 79}}));
  EXPECT_TRUE(result.objects[0].trace.instance_inside_roi);
  EXPECT_GE(result.objects[0].pixel_bbox[0], input.bbox[0]);
  EXPECT_GE(result.objects[0].pixel_bbox[1], input.bbox[1]);
  EXPECT_LE(result.objects[0].pixel_bbox[2], input.bbox[2]);
  EXPECT_LE(result.objects[0].pixel_bbox[3], input.bbox[3]);
}

TEST(GeometrySegmentation, SeedPixelsAreMeasuredCorrectly)
{
  Scene scene = make_scene(0.0);
  scene.fill_depth_mm(40, 30, 59, 49, 650.0);
  scene.fill_mask(40, 30, 59, 49);

  const SegmentationResult result = segment_rgbd_instances(make_input(scene));

  ASSERT_EQ(result.objects.size(), 1U);
  EXPECT_EQ(result.trace.color_mask_pixels, 400U);
  EXPECT_EQ(result.trace.seed_pixels, 400U);
  EXPECT_EQ(result.objects[0].trace.seed_pixels, 400U);
  EXPECT_EQ(result.objects[0].trace.grown_pixels, 400U);
  EXPECT_EQ(result.objects[0].trace.stored_points, 400U);
  EXPECT_DOUBLE_EQ(result.objects[0].trace.growth_ratio, 1.0);
}

TEST(GeometrySegmentation, GrowthOutsideColorMaskIsCounted)
{
  Scene scene = make_scene(0.0);
  // 深度面 20x20 连续，但颜色只命中中心 2x2：允许补全，同时必须如实计数。
  scene.fill_depth_mm(40, 30, 59, 49, 650.0);
  scene.fill_mask(49, 39, 50, 40);

  const SegmentationResult result = segment_rgbd_instances(make_input(scene));

  ASSERT_EQ(result.objects.size(), 1U);
  const auto & trace = result.objects[0].trace;
  EXPECT_EQ(trace.seed_pixels, 4U);
  EXPECT_EQ(trace.grown_pixels, 400U);
  EXPECT_EQ(trace.stored_points, 400U);
  EXPECT_EQ(trace.outside_color_pixels, 396U);
  EXPECT_DOUBLE_EQ(trace.growth_ratio, 100.0);
  EXPECT_NEAR(trace.outside_color_ratio, 0.99, 1e-12);
}

TEST(GeometrySegmentation, GrownPixelsRemainDistinctFromStoredPointsAfterCap)
{
  constexpr int width = 500;
  constexpr int height = 500;
  nvwa::perception::DepthImage depth;
  depth.width = width;
  depth.height = height;
  depth.values.assign(static_cast<std::size_t>(width) * height, 650.0F);
  nvwa::perception::ColorComponentMask mask;
  mask.width = width;
  mask.height = height;
  mask.data.assign(static_cast<std::size_t>(width) * height, 1U);

  SegmentationInput input;
  input.depth = &depth;
  input.mask = &mask;
  input.intrinsics.fx = 600.0;
  input.intrinsics.fy = 600.0;
  input.intrinsics.cx = width / 2.0;
  input.intrinsics.cy = height / 2.0;
  input.intrinsics.width = width;
  input.intrinsics.height = height;
  input.bbox = {{0, 0, width - 1, height - 1}};
  input.min_points = 60;

  const SegmentationResult result = segment_rgbd_instances(input);

  ASSERT_EQ(result.objects.size(), 1U);
  const auto & object = result.objects[0];
  EXPECT_EQ(object.state, SegmentState::BACKGROUND_CONNECTED);
  EXPECT_EQ(object.trace.grown_pixels, 250000U);
  EXPECT_EQ(object.trace.stored_points, 200000U);
  EXPECT_EQ(object.point_count(), 200000U);
  EXPECT_EQ(object.trace.seed_pixels, 250000U);
}

// ---------------------------------------------------------------------------
// 内参与深度尺寸不一致时必须拒绝：宁可不做，也不给一份缩放错的几何。
// ---------------------------------------------------------------------------
TEST(GeometrySegmentation, SizeMismatchIsRejected)
{
  Scene scene = make_scene(0.0);
  scene.fill_depth_mm(40, 30, 79, 69, 600.0);
  scene.fill_mask(40, 30, 79, 69);

  SegmentationInput input = make_input(scene);
  input.intrinsics.width = 640;  // 与深度图的 120 不一致
  input.intrinsics.height = 480;

  const SegmentationResult result = segment_rgbd_instances(input);
  EXPECT_EQ(result.status, "ROI_EMPTY");
  EXPECT_TRUE(result.objects.empty());
}

// W1-R7.4: bench-only halo must stop constant-depth growth off color support.
TEST(GeometrySegmentation, PreviewColorHaloContainsBackgroundExpansion)
{
  Scene scene = make_scene(600.0);
  scene.fill_mask(40, 35, 59, 54);
  SegmentationInput unlimited = make_input(scene);
  const auto old_result = segment_rgbd_instances(unlimited);
  SegmentationInput guided = make_input(scene);
  guided.color_halo_px = 3;
  const auto new_result = segment_rgbd_instances(guided);
  EXPECT_GT(old_result.trace.grown_pixels, new_result.trace.grown_pixels);
  EXPECT_GT(new_result.trace.grown_pixels, 400U);
  EXPECT_LE(new_result.trace.grown_pixels, 26U * 26U);
  EXPECT_EQ(guided.color_halo_px, 3);
  EXPECT_EQ(unlimited.color_halo_px, -1);
}

// 预处理的正确性与性能测试。
//
// 这个文件守的是**两个曾经真实发生过的性能事故**，以及为修它们而引入的等价性风险：
//
// | 事故 | 症状 | 现在 |
// |---|---|---|
// | 2D 连通域用逐像素 BFS（纯解释执行） | 848×480 一帧 **399 ms** | OpenCV 路径 **<1 ms** |
// | 点云逐点转成对象列表 | 40 万点 **417 ms** | 深度图反投影 **<1 ms** |
//
// C++ 侧只保留 OpenCV 一条路径（回退路径不移植），因此"两条路径对拍"变成
// "连域结果必须与逐像素分类**逐字段一致**"：把 cv2 的标签与颜色模型的 classify
// 对齐着验，等价性风险仍然被盯住。
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include "nvwa_facts/color.hpp"
#include "nvwa_facts/tf.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/preprocess.hpp"
#include "test_support.hpp"

namespace
{
using nvwa::facts::CameraIntrinsics;
using nvwa::facts::ImageFrame;
using nvwa::facts::TeamColor;
using nvwa::facts::Vec3;
using nvwa::perception::ColorComponent;
using nvwa::perception::DepthImage;
using nvwa::perception::ImagePreprocessor;

ImageFrame synthetic_frame(int width = 848, int height = 480)
{
  ImageFrame frame;
  frame.width = width;
  frame.height = height;
  frame.rgb.assign(
    static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3U,
    static_cast<std::uint8_t>(0));
  for (std::size_t index = 0; index < frame.rgb.size(); index += 3U) {
    frame.rgb[index] = nvwa::perception::test_support::BACKGROUND_PIXEL[0];
    frame.rgb[index + 1] = nvwa::perception::test_support::BACKGROUND_PIXEL[1];
    frame.rgb[index + 2] = nvwa::perception::test_support::BACKGROUND_PIXEL[2];
  }

  auto block = [&frame, width, height](int x0, int y0, int size, const nvwa::facts::color::Rgb & color) {
    // 性能基准会用 640 宽的帧；右下色块会被画面边缘裁掉，但绝不能越界写坏测试进程。
    const int x_begin = std::max(0, x0);
    const int x_end = std::min(width, x0 + size);
    const int y_begin = std::max(0, y0);
    const int y_end = std::min(height, y0 + size);
    for (int y = y_begin; y < y_end; ++y) {
      for (int x = x_begin; x < x_end; ++x) {
        const std::size_t offset =
          (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
           static_cast<std::size_t>(x)) *
          3U;
        frame.rgb[offset] = static_cast<std::uint8_t>(color[0]);
        frame.rgb[offset + 1] = static_cast<std::uint8_t>(color[1]);
        frame.rgb[offset + 2] = static_cast<std::uint8_t>(color[2]);
      }
    }
  };
  block(200, 180, 120, nvwa::perception::test_support::RED_PIXEL);
  block(430, 180, 70, nvwa::perception::test_support::BLUE_PIXEL);
  block(600, 300, 60, nvwa::perception::test_support::RED_PIXEL);
  frame.stamp_s = 0.0;
  return frame;
}

nvwa::facts::color::ChromaticityColorModel default_color_model()
{
  return nvwa::facts::color::ChromaticityColorModel{};
}

// ---------------------------------------------------------------------------
// 2D 连通域
// ---------------------------------------------------------------------------
TEST(ImagePreprocessor, BackendIsOpenCV)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, true);
  EXPECT_EQ(preprocessor.backend(), "cv2");
  EXPECT_TRUE(ImagePreprocessor::opencv_backend_available());
}

TEST(ImagePreprocessor, PythonBackendIsNotPorted)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, false);
  EXPECT_EQ(preprocessor.backend(), "unavailable");
  EXPECT_TRUE(preprocessor.components(synthetic_frame()).empty());
}

TEST(ImagePreprocessor, ComponentsFoundAndSorted)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, true);
  const std::vector<ColorComponent> components = preprocessor.components(synthetic_frame());

  ASSERT_EQ(components.size(), 3U);
  // 面积降序：红 120² -> 蓝 70² -> 红 60²。
  EXPECT_EQ(components[0].color, TeamColor::RED);
  EXPECT_EQ(components[0].pixel_count, 120 * 120);
  EXPECT_EQ(components[0].bbox, (std::array<int, 4>{{200, 180, 319, 299}}));
  EXPECT_NEAR(components[0].centroid_px[0], 259.5, 0.6);
  EXPECT_NEAR(components[0].centroid_px[1], 239.5, 0.6);
  EXPECT_NEAR(components[0].fill_ratio, 1.0, 1e-6);
  EXPECT_EQ(components[0].area_px(), 120 * 120);
  EXPECT_NEAR(components[0].edge_px(), 119.0, 1e-9);

  EXPECT_EQ(components[1].color, TeamColor::BLUE);
  EXPECT_EQ(components[1].pixel_count, 70 * 70);
  EXPECT_EQ(components[1].bbox, (std::array<int, 4>{{430, 180, 499, 249}}));

  EXPECT_EQ(components[2].color, TeamColor::RED);
  EXPECT_EQ(components[2].pixel_count, 60 * 60);
  EXPECT_EQ(components[2].bbox, (std::array<int, 4>{{600, 300, 659, 359}}));
}

TEST(ImagePreprocessor, ConnectivityIsFourNeighbour)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 1, true);

  ImageFrame frame;
  frame.width = 16;
  frame.height = 16;
  frame.rgb.assign(16U * 16U * 3U, 0U);
  auto paint = [&frame](int x, int y) {
    const std::size_t offset =
      (static_cast<std::size_t>(y) * 16U + static_cast<std::size_t>(x)) * 3U;
    frame.rgb[offset] = static_cast<std::uint8_t>(nvwa::perception::test_support::RED_PIXEL[0]);
    frame.rgb[offset + 1] = static_cast<std::uint8_t>(nvwa::perception::test_support::RED_PIXEL[1]);
    frame.rgb[offset + 2] = static_cast<std::uint8_t>(nvwa::perception::test_support::RED_PIXEL[2]);
  };
  paint(5, 5);
  paint(6, 6);  // 对角相邻

  const std::vector<ColorComponent> components = preprocessor.components(frame);
  ASSERT_EQ(components.size(), 2U);
  EXPECT_EQ(components[0].pixel_count, 1);
  EXPECT_EQ(components[1].pixel_count, 1);
}

TEST(ImagePreprocessor, RoiCropsBlocksOutside)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.5, 0.0, 1.0, 1.0}, 200, true);
  const std::vector<ColorComponent> components = preprocessor.components(synthetic_frame());
  // x >= 424 的只剩蓝块（430..499）；两块红块（200..319、600..659）里后一块仍在 ROI 内。
  ASSERT_EQ(components.size(), 2U);
  bool blue_seen = false;
  bool red_at_600 = false;
  for (const ColorComponent & component : components) {
    if (component.color == TeamColor::BLUE) {
      blue_seen = true;
    }
    if (component.color == TeamColor::RED && component.bbox[0] == 600) {
      red_at_600 = true;
    }
  }
  EXPECT_TRUE(blue_seen);
  EXPECT_TRUE(red_at_600);
}

TEST(ImagePreprocessor, EmptyFrameIsHandled)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, true);

  ImageFrame frame;
  frame.width = 8;
  frame.height = 8;
  frame.rgb.assign(
    8U * 8U * 3U, 0U);
  for (std::size_t index = 0; index < frame.rgb.size(); index += 3U) {
    frame.rgb[index] = nvwa::perception::test_support::BACKGROUND_PIXEL[0];
    frame.rgb[index + 1] = nvwa::perception::test_support::BACKGROUND_PIXEL[1];
    frame.rgb[index + 2] = nvwa::perception::test_support::BACKGROUND_PIXEL[2];
  }
  EXPECT_TRUE(preprocessor.components(frame).empty());
}

TEST(ImagePreprocessor, CountsMatchPerPixelClassification)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, true);
  const ImageFrame frame = synthetic_frame();
  const std::vector<ColorComponent> components = preprocessor.components(frame);

  int red_by_components = 0;
  int blue_by_components = 0;
  for (const ColorComponent & component : components) {
    if (component.color == TeamColor::RED) {
      red_by_components += component.pixel_count;
    } else if (component.color == TeamColor::BLUE) {
      blue_by_components += component.pixel_count;
    }
  }

  int red_by_pixel = 0;
  int blue_by_pixel = 0;
  for (int y = 0; y < frame.height; ++y) {
    for (int x = 0; x < frame.width; ++x) {
      const std::array<std::uint8_t, 3> rgb = frame.pixel(x, y);
      const TeamColor color = model.classify(
        nvwa::facts::color::Rgb{
          static_cast<int>(rgb[0]), static_cast<int>(rgb[1]), static_cast<int>(rgb[2])});
      if (color == TeamColor::RED) {
        ++red_by_pixel;
      } else if (color == TeamColor::BLUE) {
        ++blue_by_pixel;
      }
    }
  }
  EXPECT_EQ(red_by_components, red_by_pixel);
  EXPECT_EQ(blue_by_components, blue_by_pixel);
  EXPECT_EQ(red_by_pixel, 120 * 120 + 60 * 60);
  EXPECT_EQ(blue_by_pixel, 70 * 70);
}

TEST(ImagePreprocessor, FrameValidateRejectsBadBuffer)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, true);
  ImageFrame frame;
  frame.width = 10;
  frame.height = 10;
  frame.rgb.assign(10, 0);  // 应该是 300
  EXPECT_THROW(preprocessor.components(frame), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// 可回溯扫描（scan）
// ---------------------------------------------------------------------------
TEST(ImagePreprocessor, ScanMatchesComponentsAndCarriesMask)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, true);
  const ImageFrame frame = synthetic_frame();
  const nvwa::perception::ColorScanResult scan = preprocessor.scan(frame);

  EXPECT_EQ(scan.status, "OK");
  EXPECT_EQ(scan.backend, "cv2");
  const std::vector<ColorComponent> components = preprocessor.components(frame);
  ASSERT_EQ(scan.candidates.size(), components.size());
  ASSERT_EQ(scan.candidates.size(), 3U);
  EXPECT_EQ(scan.candidates[0].component.bbox, components[0].bbox);
  EXPECT_EQ(scan.candidates[2].component.bbox, components[2].bbox);

  // 原始命中统计：与逐像素分类一致（本用例同 CountsMatchPerPixelClassification）。
  EXPECT_EQ(scan.stats.red_hit_pixels, 120 * 120 + 60 * 60);
  EXPECT_EQ(scan.stats.blue_hit_pixels, 70 * 70);
  EXPECT_EQ(scan.stats.red_components_total, 2);
  EXPECT_EQ(scan.stats.blue_components_total, 1);
  EXPECT_EQ(scan.stats.rejected_too_small, 0);

  // 最大候选是 120² 红块，掩膜逐像素可回溯。
  const nvwa::perception::ColorCandidate & candidate = scan.candidates[0];
  EXPECT_EQ(candidate.candidate_id, 0);
  EXPECT_EQ(candidate.component.color, TeamColor::RED);
  EXPECT_EQ(candidate.mask.count(), static_cast<std::size_t>(120 * 120));
  EXPECT_EQ(candidate.mask.width, 120);
  EXPECT_EQ(candidate.mask.height, 120);
  EXPECT_EQ(candidate.mask.x0, 200);
  EXPECT_EQ(candidate.mask.y0, 180);
  EXPECT_TRUE(candidate.mask.at(200, 180));
  EXPECT_TRUE(candidate.mask.at(319, 299));
  EXPECT_FALSE(candidate.mask.at(199, 180));
  EXPECT_FALSE(candidate.mask.at(320, 300));
}

TEST(ImagePreprocessor, ScanMaskIsActualPixelsNotBboxFill)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 1, true);
  ImageFrame frame;
  frame.width = 16;
  frame.height = 16;
  frame.rgb.assign(16U * 16U * 3U, 0U);
  auto paint = [&frame](int x, int y) {
    const std::size_t offset =
      (static_cast<std::size_t>(y) * 16U + static_cast<std::size_t>(x)) * 3U;
    frame.rgb[offset] = static_cast<std::uint8_t>(nvwa::perception::test_support::BLUE_PIXEL[0]);
    frame.rgb[offset + 1] = static_cast<std::uint8_t>(nvwa::perception::test_support::BLUE_PIXEL[1]);
    frame.rgb[offset + 2] = static_cast<std::uint8_t>(nvwa::perception::test_support::BLUE_PIXEL[2]);
  };
  // L 形：顶行 4 像素 + 左列 3 像素 = 7 像素，bbox 4×4（16 像素）。
  paint(2, 2);
  paint(3, 2);
  paint(4, 2);
  paint(5, 2);
  paint(2, 3);
  paint(2, 4);
  paint(2, 5);

  const nvwa::perception::ColorScanResult scan = preprocessor.scan(frame);
  ASSERT_EQ(scan.candidates.size(), 1U);
  const nvwa::perception::ColorCandidate & candidate = scan.candidates[0];
  EXPECT_EQ(candidate.component.pixel_count, 7);
  EXPECT_NEAR(candidate.component.fill_ratio, 7.0 / 16.0, 1e-9);
  EXPECT_EQ(candidate.mask.count(), 7U);
  // bbox 内但非命中的像素必须为 0：这正是"不是用 bbox 填满冒充掩膜"的证据。
  EXPECT_FALSE(candidate.mask.at(5, 5));
  EXPECT_TRUE(candidate.mask.at(2, 2));
  EXPECT_TRUE(candidate.mask.at(5, 2));
  EXPECT_TRUE(candidate.mask.at(2, 5));
}

TEST(ImagePreprocessor, ScanReportsBackendUnavailable)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, false);
  const nvwa::perception::ColorScanResult scan = preprocessor.scan(synthetic_frame());
  EXPECT_EQ(scan.status, "BACKEND_UNAVAILABLE");
  EXPECT_TRUE(scan.candidates.empty());
  EXPECT_TRUE(scan.rejected.empty());
}

TEST(ImagePreprocessor, ScanReportsNoPixels)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, true);
  ImageFrame frame;
  frame.width = 8;
  frame.height = 8;
  frame.rgb.assign(8U * 8U * 3U, 0U);
  for (std::size_t index = 0; index < frame.rgb.size(); index += 3U) {
    frame.rgb[index] = nvwa::perception::test_support::BACKGROUND_PIXEL[0];
    frame.rgb[index + 1] = nvwa::perception::test_support::BACKGROUND_PIXEL[1];
    frame.rgb[index + 2] = nvwa::perception::test_support::BACKGROUND_PIXEL[2];
  }
  const nvwa::perception::ColorScanResult scan = preprocessor.scan(frame);
  EXPECT_EQ(scan.status, "NO_PIXELS");
  EXPECT_EQ(scan.stats.red_hit_pixels, 0);
  EXPECT_EQ(scan.stats.blue_hit_pixels, 0);
  EXPECT_TRUE(scan.candidates.empty());
}

TEST(ImagePreprocessor, ScanReportsRoiEmpty)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  // x_min > x_max -> ROI 空
  const ImagePreprocessor preprocessor(model, {0.9, 0.0, 0.1, 1.0}, 200, true);
  const nvwa::perception::ColorScanResult scan = preprocessor.scan(synthetic_frame());
  EXPECT_EQ(scan.status, "ROI_EMPTY");
  EXPECT_TRUE(scan.candidates.empty());
}

TEST(ImagePreprocessor, ScanTracksRejectedTooSmall)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 100000, true);
  const nvwa::perception::ColorScanResult scan = preprocessor.scan(synthetic_frame());
  // 有命中像素，因此不是 NO_PIXELS；但所有连通域都低于 min_pixels。
  EXPECT_EQ(scan.status, "OK");
  EXPECT_TRUE(scan.candidates.empty());
  EXPECT_EQ(scan.stats.rejected_too_small, 3);
  ASSERT_EQ(scan.rejected.size(), 3U);
  EXPECT_EQ(scan.rejected[0].component.pixel_count, 120 * 120);
  EXPECT_TRUE(scan.rejected[0].mask.empty());
}

TEST(ImagePreprocessor, ScanCarriesCameraSourceAndStamp)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.0, 0.0, 1.0, 1.0}, 200, true);
  ImageFrame frame = synthetic_frame();
  frame.stamp_s = 123.456;
  frame.frame_id = "camera_wrist_optical_frame";
  const nvwa::perception::ColorScanResult scan = preprocessor.scan(frame, 32, "wrist");
  ASSERT_FALSE(scan.candidates.empty());
  EXPECT_EQ(scan.candidates[0].camera_id, "wrist");
  EXPECT_DOUBLE_EQ(scan.candidates[0].capture_stamp_s, 123.456);
  EXPECT_EQ(scan.candidates[0].frame_id, "camera_wrist_optical_frame");
  EXPECT_EQ(scan.candidates[0].image_width, 848);
  EXPECT_EQ(scan.candidates[0].image_height, 480);
}

// ---------------------------------------------------------------------------
// 深度图反投影
// ---------------------------------------------------------------------------
class DepthToPointsTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    intrinsics_.fx = 447.0;
    intrinsics_.fy = 447.0;
    intrinsics_.cx = 424.0;
    intrinsics_.cy = 240.0;
    intrinsics_.width = 848;
    intrinsics_.height = 480;
    depth_.width = 848;
    depth_.height = 480;
    depth_.values.assign(848U * 480U, 1.0F);
    depth_.frame_id = "head_camera_link";
  }

  CameraIntrinsics intrinsics_;
  DepthImage depth_;
};

TEST_F(DepthToPointsTest, CenterPixelMapsToOpticalAxis)
{
  const std::vector<Vec3> points =
    nvwa::perception::depth_to_points(depth_, intrinsics_, std::array<int, 4>{{424, 240, 424, 240}});
  ASSERT_EQ(points.size(), 1U);
  EXPECT_NEAR(points[0].x, 0.0, 1e-6);
  EXPECT_NEAR(points[0].y, 0.0, 1e-6);
  EXPECT_NEAR(points[0].z, 1.0, 1e-6);
}

TEST_F(DepthToPointsTest, OffsetPixelMatchesPinholeFormula)
{
  const std::vector<Vec3> points =
    nvwa::perception::depth_to_points(depth_, intrinsics_, std::array<int, 4>{{524, 240, 524, 240}});
  ASSERT_EQ(points.size(), 1U);
  EXPECT_NEAR(points[0].x, 100.0 / intrinsics_.fx, 1e-6);
}

TEST_F(DepthToPointsTest, OnlyBboxIsProjected)
{
  const std::vector<Vec3> window =
    nvwa::perception::depth_to_points(depth_, intrinsics_, std::array<int, 4>{{200, 180, 299, 279}});
  EXPECT_EQ(window.size(), 100U * 100U);
  const std::vector<Vec3> whole = nvwa::perception::depth_to_points(depth_, intrinsics_);
  EXPECT_EQ(whole.size(), 848U * 480U);
  EXPECT_GT(whole.size(), window.size() * 40U);
}

TEST_F(DepthToPointsTest, MaskConstrainsToColoredPixelsOnly)
{
  // T3/M2：膨胀 bbox 只是搜索窗，真实几何点必须落在颜色掩膜内，
  // 不能把 bbox 里的桌面/背景一起反投影进几何。
  // 掩膜只覆盖 10x10 窗口里左上角 4x4 的"块顶面"像素。
  nvwa::perception::ColorComponentMask mask;
  mask.width = 4;
  mask.height = 4;
  mask.x0 = 200;
  mask.y0 = 180;
  mask.data.assign(4U * 4U, 1U);

  const std::array<int, 4> bbox{{200, 180, 209, 189}};  // 10x10 搜索窗（膨胀 bbox）
  const std::vector<Vec3> unmasked =
    nvwa::perception::depth_to_points(depth_, intrinsics_, bbox);
  EXPECT_EQ(unmasked.size(), 10U * 10U);

  const std::vector<Vec3> masked =
    nvwa::perception::depth_to_points(depth_, intrinsics_, bbox, 1.0, 4.0, &mask);
  EXPECT_EQ(masked.size(), 4U * 4U);
}

TEST_F(DepthToPointsTest, NullMaskEqualsUnmasked)
{
  const std::array<int, 4> bbox{{200, 180, 209, 189}};
  const std::vector<Vec3> a =
    nvwa::perception::depth_to_points(depth_, intrinsics_, bbox);
  const std::vector<Vec3> b =
    nvwa::perception::depth_to_points(depth_, intrinsics_, bbox, 1.0, 4.0, nullptr);
  EXPECT_EQ(a.size(), b.size());
}

TEST_F(DepthToPointsTest, InvalidDepthsAreDropped)
{
  depth_.values[0] = 0.0F;
  depth_.values[848 + 1] = std::numeric_limits<float>::quiet_NaN();
  depth_.values[2 * 848 + 2] = 99.0F;  // 超 max_range
  const std::vector<Vec3> points =
    nvwa::perception::depth_to_points(depth_, intrinsics_, std::array<int, 4>{{0, 0, 3, 3}}, 1.0, 4.0);
  EXPECT_LT(points.size(), 16U);
  for (const Vec3 & point : points) {
    EXPECT_TRUE(std::isfinite(point.z));
    EXPECT_GT(point.z, 0.0);
    EXPECT_LE(point.z, 4.0);
  }
}

TEST_F(DepthToPointsTest, MillimetreEncoding)
{
  DepthImage millimetres;
  millimetres.width = depth_.width;
  millimetres.height = depth_.height;
  millimetres.values.assign(depth_.values.size(), 1000.0F);
  const std::vector<Vec3> points = nvwa::perception::depth_to_points(
    millimetres, intrinsics_, std::array<int, 4>{{424, 240, 424, 240}}, 0.001);
  ASSERT_EQ(points.size(), 1U);
  EXPECT_NEAR(points[0].z, 1.0, 1e-6);
}

TEST_F(DepthToPointsTest, LengthMismatchThrows)
{
  DepthImage broken = depth_;
  broken.values.resize(10);
  EXPECT_THROW(
    nvwa::perception::depth_to_points(broken, intrinsics_), std::invalid_argument);
}

TEST_F(DepthToPointsTest, ProjectedBboxIsConsistent)
{
  const std::vector<Vec3> camera_points =
    nvwa::perception::depth_to_points(depth_, intrinsics_, std::array<int, 4>{{400, 220, 450, 260}});
  const std::array<int, 4> bbox{{410, 230, 440, 250}};
  const std::vector<Vec3> selected = nvwa::perception::points_in_projected_bbox(
    camera_points, bbox, intrinsics_, "head_camera_link", "head_camera_link");

  std::size_t expected = 0;
  for (const Vec3 & point : camera_points) {
    const double u = intrinsics_.fx * point.x / point.z + intrinsics_.cx;
    const double v = intrinsics_.fy * point.y / point.z + intrinsics_.cy;
    if (u >= 410.0 && u <= 440.0 && v >= 230.0 && v <= 250.0) {
      ++expected;
    }
  }
  EXPECT_EQ(selected.size(), expected);
  EXPECT_FALSE(selected.empty());
}

TEST_F(DepthToPointsTest, FrameMismatchIsRejected)
{
  const std::vector<Vec3> points{{1.0, 0.0, 1.0}};
  EXPECT_THROW(
    nvwa::perception::points_in_projected_bbox(
      points, std::array<int, 4>{{0, 0, 10, 10}}, intrinsics_, "base_link", "head_camera_link"),
    nvwa::facts::tf::FrameMismatch);
}

// ---------------------------------------------------------------------------
// 深度统计（T3）
// ---------------------------------------------------------------------------
TEST(DepthStatisticsTest, ConstantPlaneGivesFullRatioAndDistance)
{
  DepthImage depth;
  depth.width = 16;
  depth.height = 16;
  depth.values.assign(16U * 16U, 1.2F);
  const nvwa::perception::DepthStatistics stat =
    nvwa::perception::depth_statistics(depth, std::array<int, 4>{{2, 2, 9, 9}});
  EXPECT_EQ(stat.status, "OK");
  EXPECT_EQ(stat.total_count, 8 * 8);
  EXPECT_EQ(stat.sample_count, 8 * 8);
  EXPECT_DOUBLE_EQ(stat.valid_ratio, 1.0);
  // float 1.2F -> double 会带 ~5e-8 误差，用 1e-6 容差。
  EXPECT_NEAR(stat.median_m, 1.2, 1e-6);
  EXPECT_NEAR(stat.p10_m, 1.2, 1e-6);
  EXPECT_NEAR(stat.p90_m, 1.2, 1e-6);
  EXPECT_NEAR(stat.distance_m, 1.2, 1e-6);
}

// 口径分离（reviewer 要求）：矩形 ROI 比例与颜色 mask 比例是两个不同的数。
// 现实里的常态就是"背景（桌面）没深度、件本身深度很好"——只看 ROI 比例会误判成不可测，
// 反过来"桌面很满、件上没深度"则会被伪装成可测。两者必须同时给出。
TEST(DepthStatisticsTest, MaskRatioIsSeparateFromRoiRatio)
{
  DepthImage depth;
  depth.width = 8;
  depth.height = 8;
  depth.values.assign(8U * 8U, 1.0F);
  // 左半（x<4，掩膜之外）没有深度 —— 相当于桌面/背景。
  for (int v = 0; v < 8; ++v) {
    for (int u = 0; u < 4; ++u) {
      depth.values[static_cast<std::size_t>(v) * 8U + static_cast<std::size_t>(u)] = 0.0F;
    }
  }
  // 颜色掩膜只覆盖右半（真正的那块件）。
  nvwa::perception::ColorComponentMask mask;
  mask.width = 4;
  mask.height = 8;
  mask.x0 = 4;
  mask.y0 = 0;
  mask.data.assign(4U * 8U, 1U);

  const nvwa::perception::DepthStatistics stat =
    nvwa::perception::depth_statistics(depth, std::array<int, 4>{{0, 0, 7, 7}}, 1.0, 4.0, 0.05, &mask);

  EXPECT_EQ(stat.status, "OK");
  // 矩形 ROI 口径：一半像素无效。
  EXPECT_EQ(stat.total_count, 64);
  EXPECT_EQ(stat.sample_count, 32);
  EXPECT_DOUBLE_EQ(stat.valid_ratio, 0.5);
  // mask 口径：件本身 100% 有深度。
  EXPECT_EQ(stat.mask_pixel_count, 32);
  EXPECT_DOUBLE_EQ(stat.mask_valid_ratio, 1.0);
  EXPECT_TRUE(stat.distribution_uses_mask);
  EXPECT_NEAR(stat.median_m, 1.0, 1e-6);
}

TEST(DepthStatisticsTest, WithoutMaskTheMaskRatioStaysUnknownNotZero)
{
  // 没给 mask 时必须显式"未知"(NaN)，不能填 0 —— 填 0 会被读成"件完全没有深度"。
  DepthImage depth;
  depth.width = 4;
  depth.height = 4;
  depth.values.assign(16U, 1.0F);
  const nvwa::perception::DepthStatistics stat =
    nvwa::perception::depth_statistics(depth, std::array<int, 4>{{0, 0, 3, 3}});
  EXPECT_EQ(stat.mask_pixel_count, 0);
  EXPECT_TRUE(std::isnan(stat.mask_valid_ratio));
  EXPECT_FALSE(stat.distribution_uses_mask);
  EXPECT_DOUBLE_EQ(stat.valid_ratio, 1.0);
}

TEST(DepthStatisticsTest, InvalidDepthsAreExcluded)
{
  DepthImage depth;
  depth.width = 8;
  depth.height = 8;
  depth.values.assign(8U * 8U, 1.0F);
  // 4 个无效样本：0 / NaN / Inf / 超距。
  depth.values[0] = 0.0F;
  depth.values[1] = std::numeric_limits<float>::quiet_NaN();
  depth.values[2] = std::numeric_limits<float>::infinity();
  depth.values[3] = 99.0F;  // 超 max_range
  const nvwa::perception::DepthStatistics stat =
    nvwa::perception::depth_statistics(depth, std::array<int, 4>{{0, 0, 7, 7}});
  EXPECT_EQ(stat.total_count, 64);
  EXPECT_EQ(stat.sample_count, 60);
  EXPECT_NEAR(stat.valid_ratio, 60.0 / 64.0, 1e-9);
  EXPECT_NEAR(stat.median_m, 1.0, 1e-9);
}

TEST(DepthStatisticsTest, MillimetreEncodingIsScaled)
{
  DepthImage depth;
  depth.width = 4;
  depth.height = 4;
  depth.values.assign(4U * 4U, 1200.0F);  // 毫米
  const nvwa::perception::DepthStatistics stat =
    nvwa::perception::depth_statistics(depth, std::array<int, 4>{{0, 0, 3, 3}}, 0.001);
  EXPECT_NEAR(stat.median_m, 1.2, 1e-9);
  EXPECT_NEAR(stat.distance_m, 1.2, 1e-9);
}

TEST(DepthStatisticsTest, PercentilesSplitByDepth)
{
  DepthImage depth;
  depth.width = 8;
  depth.height = 1;
  // 全部落在默认 max_range(4.0) 内；线性分位：p10=0.85, median=2.25, p90=3.65。
  depth.values = {0.5F, 1.0F, 1.5F, 2.0F, 2.5F, 3.0F, 3.5F, 4.0F};
  const nvwa::perception::DepthStatistics stat =
    nvwa::perception::depth_statistics(depth, std::array<int, 4>{{0, 0, 7, 0}});
  EXPECT_NEAR(stat.p10_m, 0.85, 1e-6);
  EXPECT_NEAR(stat.median_m, 2.25, 1e-6);
  EXPECT_NEAR(stat.p90_m, 3.65, 1e-6);
}

TEST(DepthStatisticsTest, MissingAndEmptyAreDistinguished)
{
  DepthImage missing;
  const nvwa::perception::DepthStatistics miss =
    nvwa::perception::depth_statistics(missing, std::array<int, 4>{{0, 0, 3, 3}});
  EXPECT_EQ(miss.status, "DEPTH_MISSING");

  DepthImage empty;
  empty.width = 4;
  empty.height = 4;
  empty.values.assign(4U * 4U, 0.0F);  // 全 0 = 全无效
  const nvwa::perception::DepthStatistics inv =
    nvwa::perception::depth_statistics(empty, std::array<int, 4>{{0, 0, 3, 3}});
  EXPECT_EQ(inv.status, "DEPTH_INVALID");
  EXPECT_EQ(inv.sample_count, 0);
  EXPECT_DOUBLE_EQ(inv.valid_ratio, 0.0);

  const nvwa::perception::DepthStatistics roi =
    nvwa::perception::depth_statistics(empty, std::array<int, 4>{{9, 9, 3, 3}});
  EXPECT_EQ(roi.status, "ROI_EMPTY");
}

// ---------------------------------------------------------------------------
// 性能门禁
// ---------------------------------------------------------------------------
TEST(PreprocessPerformance, FullFrame2DUnderBudget)
{
  const nvwa::facts::color::ChromaticityColorModel model = default_color_model();
  const ImagePreprocessor preprocessor(model, {0.02, 0.05, 0.98, 0.95}, 60, true);
  const ImageFrame frame = synthetic_frame(640, 480);

  ASSERT_EQ(preprocessor.components(frame).size(), 3U);  // 预热 + 结果检查
  const int runs = 10;
  const auto started = std::chrono::steady_clock::now();
  for (int index = 0; index < runs; ++index) {
    const std::vector<ColorComponent> components = preprocessor.components(frame);
    ASSERT_EQ(components.size(), 3U);
  }
  const auto finished = std::chrono::steady_clock::now();
  const double elapsed_ms =
    std::chrono::duration<double, std::milli>(finished - started).count() / runs;

  // BENCH 行由 CTest 输出保留，报告里直接引用这个实测值。
  std::cout << "[BENCH] ImagePreprocessor.components(640x480) = " << elapsed_ms << " ms/frame\n";
  EXPECT_LT(elapsed_ms, 50.0) << "640x480 全帧 2D 用了 " << elapsed_ms << " ms，疑似退回逐元素实现";
}

TEST(PreprocessPerformance, DepthProjectionIsFast)
{
  CameraIntrinsics intrinsics;
  intrinsics.fx = 447.0;
  intrinsics.fy = 447.0;
  intrinsics.cx = 424.0;
  intrinsics.cy = 240.0;
  DepthImage depth;
  depth.width = 848;
  depth.height = 480;
  depth.values.assign(848U * 480U, 1.0F);

  nvwa::perception::depth_to_points(depth, intrinsics, std::array<int, 4>{{0, 0, 99, 99}});  // 预热
  const int runs = 5;
  const auto started = std::chrono::steady_clock::now();
  for (int index = 0; index < runs; ++index) {
    const std::vector<Vec3> points =
      nvwa::perception::depth_to_points(depth, intrinsics, std::array<int, 4>{{100, 100, 399, 399}});
    ASSERT_EQ(points.size(), 90000U);
  }
  const auto finished = std::chrono::steady_clock::now();
  const double elapsed_ms =
    std::chrono::duration<double, std::milli>(finished - started).count() / runs;
  std::cout << "[BENCH] depth_to_points(90k) = " << elapsed_ms << " ms\n";
  EXPECT_LT(elapsed_ms, 30.0) << "9 万点反投影用了 " << elapsed_ms << " ms";
}
}  // namespace

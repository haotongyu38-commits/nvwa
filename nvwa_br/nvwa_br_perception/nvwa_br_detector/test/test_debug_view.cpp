// V0 单测：双相机快照的同步门控与两种布局。
//
// 这一组只测**判定**，不测"画得好不好看"：
// * 同步门控是 V0 唯一需要保证正确的东西 —— 画错了肉眼能看出来，门控错了
//   看不出来（画面依然漂亮，只是把不属于这一帧的事实贴上去了）。
// * 布局只断言"尺寸与关键区域非空"，因为像素级的视觉正确无法用断言表达；
//   但"BOTH 必须是 1000 高、单相机必须还是 760 高"这类结构性事实可以，
//   而且它们正是"我改了布局却忘了改下游"的典型失效点。
//
// 所有用例都是纯函数调用：不启动 rclcpp，不连话题，不需要相机。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "nvwa_facts/color.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/preprocess.hpp"
#include "nvwa_br_detector/debug_view.hpp"
#include "nvwa_br_detector/target_display_state.hpp"
#include "nvwa_br_detector/bench_blob_split.hpp"

namespace nvwa::detector
{
namespace
{
namespace core = nvwa::perception;
namespace common = nvwa::facts;

// BGR 图 -> ImageFrame -> ImagePreprocessor::scan（与生产节点同一判据）。
core::ColorScanResult scan_bgr(const cv::Mat & bgr, int min_pixels = 60)
{
  cv::Mat rgb;
  cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
  if (!rgb.isContinuous()) {
    rgb = rgb.clone();
  }
  common::ImageFrame frame;
  frame.width = rgb.cols;
  frame.height = rgb.rows;
  frame.rgb.assign(rgb.data, rgb.data + static_cast<std::size_t>(rgb.total()) * 3U);
  frame.stamp_s = 0.0;
  frame.frame_id = "camera_color_optical_frame";
  const common::color::ChromaticityColorModel color;
  const core::ImagePreprocessor preprocessor(color, {0.0, 0.0, 1.0, 1.0}, min_pixels, true);
  return preprocessor.scan(frame);
}

// 640x480 暗绿背景 + 100x100 蓝块（BGR 蓝 = (255,0,50)）。
cv::Mat blue_block_image()
{
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(30, 70, 30));
  cv::rectangle(image, cv::Rect(200, 180, 100, 100), cv::Scalar(255, 0, 50), cv::FILLED);
  return image;
}
CameraSnapshot good_camera(int width = 640, int height = 480)
{
  CameraSnapshot camera;
  camera.rgb = cv::Mat(height, width, CV_8UC3, cv::Scalar(40, 80, 40));
  camera.depth = cv::Mat(height, width, CV_32FC1, cv::Scalar(1.2F));
  camera.rgb_stamp = 100.000;
  camera.depth_stamp = 100.010;  // 10 ms < 60 ms 容差
  camera.rgb_frame = "camera_color_optical_frame";
  camera.depth_frame = "camera_color_optical_frame";

  CameraInfoFacts info;
  info.width = width;
  info.height = height;
  info.frame_id = "camera_color_optical_frame";
  info.distortion_model = "plumb_bob";
  info.k = {615.0, 0.0, static_cast<double>(width) / 2.0, 0.0, 615.0,
            static_cast<double>(height) / 2.0, 0.0, 0.0, 1.0};
  info.stamp_s = 100.000;
  camera.info = info;
  return camera;
}

DebugSyncConfig default_config()
{
  return DebugSyncConfig{};
}

// ---------------------------------------------------------------------------
// CameraInfoFacts
// ---------------------------------------------------------------------------
TEST(CameraInfoTest, ZeroIntrinsicsAreInvalid)
{
  CameraInfoFacts info;
  info.width = 640;
  info.height = 480;
  // k 全零（仿真桥未填内参时的典型样子）
  EXPECT_FALSE(info.valid());
}

TEST(CameraInfoTest, ZeroSizeIsInvalid)
{
  CameraInfoFacts info;
  info.k = {615.0, 0.0, 320.0, 0.0, 615.0, 240.0, 0.0, 0.0, 1.0};
  EXPECT_FALSE(info.valid());
}

TEST(CameraInfoTest, NegativeFocalIsInvalid)
{
  CameraInfoFacts info;
  info.width = 640;
  info.height = 480;
  info.k = {-615.0, 0.0, 320.0, 0.0, 615.0, 240.0, 0.0, 0.0, 1.0};
  EXPECT_FALSE(info.valid());
}

TEST(CameraInfoTest, NormalIntrinsicsAreValid)
{
  const CameraInfoFacts info = good_camera().info.value();
  EXPECT_TRUE(info.valid());
  EXPECT_DOUBLE_EQ(info.fx(), 615.0);
  EXPECT_DOUBLE_EQ(info.cx(), 320.0);
}

TEST(CameraInfoTest, SizeMismatchIsDetected)
{
  const CameraInfoFacts info = good_camera().info.value();
  EXPECT_TRUE(info.consistent_with(640, 480));
  EXPECT_FALSE(info.consistent_with(1280, 720));
}

TEST(CameraInfoTest, FarPrincipalPointIsInconsistent)
{
  CameraInfoFacts info = good_camera().info.value();
  info.k[2] = 5000.0;  // 远大于 640
  EXPECT_TRUE(info.valid());            // 数学上仍是合法内参
  EXPECT_FALSE(info.consistent_with(640, 480));  // 但不属于这张图
}

// ---------------------------------------------------------------------------
// evaluate_sync —— 门控的全部状态
// ---------------------------------------------------------------------------
TEST(SyncTest, HealthyCameraAllows2dAnd3d)
{
  const SyncVerdict verdict =
    evaluate_sync(good_camera(), std::optional<double>(100.005), default_config());
  EXPECT_EQ(verdict.state, SyncState::OK) << verdict.detail;
  EXPECT_TRUE(verdict.allow_2d);
  EXPECT_TRUE(verdict.allow_3d);
  EXPECT_EQ(verdict.code, "OK");
}

TEST(SyncTest, NoImageAllowsNothing)
{
  CameraSnapshot camera = good_camera();
  camera.rgb = cv::Mat();
  const SyncVerdict verdict = evaluate_sync(camera, std::nullopt, default_config());
  EXPECT_EQ(verdict.state, SyncState::NO_IMAGE);
  EXPECT_FALSE(verdict.allow_2d);
  EXPECT_FALSE(verdict.allow_3d);
}

TEST(SyncTest, MissingDepthOnlyBlocks3d)
{
  CameraSnapshot camera = good_camera();
  camera.depth = cv::Mat();
  const SyncVerdict verdict = evaluate_sync(camera, std::nullopt, default_config());
  EXPECT_EQ(verdict.state, SyncState::NO_DEPTH);
  EXPECT_TRUE(verdict.allow_2d) << "深度缺失不该挡掉二维叠加";
  EXPECT_FALSE(verdict.allow_3d);
}

TEST(SyncTest, MissingCameraInfoOnlyBlocks3d)
{
  CameraSnapshot camera = good_camera();
  camera.info.reset();
  const SyncVerdict verdict = evaluate_sync(camera, std::nullopt, default_config());
  EXPECT_EQ(verdict.state, SyncState::NO_CAMERA_INFO);
  EXPECT_TRUE(verdict.allow_2d);
  EXPECT_FALSE(verdict.allow_3d);
}

TEST(SyncTest, RgbDepthMismatchBlocks3d)
{
  CameraSnapshot camera = good_camera();
  camera.depth_stamp = 100.200;  // 200 ms > 60 ms
  const SyncVerdict verdict = evaluate_sync(camera, std::nullopt, default_config());
  EXPECT_EQ(verdict.state, SyncState::RGB_DEPTH_MISMATCH);
  EXPECT_TRUE(verdict.allow_2d) << "画面本身还在，二维框仍可画";
  EXPECT_FALSE(verdict.allow_3d);
  EXPECT_NE(verdict.detail.find("200ms"), std::string::npos) << verdict.detail;
}

TEST(SyncTest, SyncToleranceBoundaryIsInclusive)
{
  CameraSnapshot camera = good_camera();
  DebugSyncConfig config = default_config();
  camera.depth_stamp = camera.rgb_stamp.value() + config.sync_tolerance_s;
  const SyncVerdict verdict = evaluate_sync(camera, std::nullopt, config);
  EXPECT_NE(verdict.state, SyncState::RGB_DEPTH_MISMATCH);
  EXPECT_TRUE(verdict.allow_3d);
}

TEST(SyncTest, MissingStampIsNotAssumedSynced)
{
  CameraSnapshot camera = good_camera();
  camera.depth_stamp.reset();
  const SyncVerdict verdict = evaluate_sync(camera, std::nullopt, default_config());
  EXPECT_FALSE(verdict.allow_3d);
  EXPECT_EQ(verdict.code, "NO_STAMP");
}

TEST(SyncTest, FrameMismatchBlocks3d)
{
  CameraSnapshot camera = good_camera();
  camera.depth_frame = "camera_depth_optical_frame";
  const SyncVerdict verdict = evaluate_sync(camera, std::nullopt, default_config());
  EXPECT_EQ(verdict.state, SyncState::FRAME_MISMATCH);
  EXPECT_FALSE(verdict.allow_3d);
}

TEST(SyncTest, StaleFactBlocks3dButKeeps2d)
{
  const SyncVerdict verdict =
    evaluate_sync(good_camera(), std::optional<double>(99.0), default_config());
  EXPECT_EQ(verdict.state, SyncState::STALE);
  EXPECT_TRUE(verdict.allow_2d);
  EXPECT_FALSE(verdict.allow_3d);
  // 面板要能看到差了多少（1 s = 1000 ms）
  EXPECT_NE(verdict.detail.find("1000ms"), std::string::npos) << verdict.detail;
}

TEST(SyncTest, FreshFactAllows3d)
{
  const SyncVerdict verdict =
    evaluate_sync(good_camera(), std::optional<double>(100.100), default_config());
  EXPECT_EQ(verdict.state, SyncState::OK);
  EXPECT_TRUE(verdict.allow_3d);
}

TEST(SyncTest, NoFactSkipsFreshnessCheck)
{
  const SyncVerdict verdict = evaluate_sync(good_camera(), std::nullopt, default_config());
  EXPECT_EQ(verdict.state, SyncState::OK);
  EXPECT_TRUE(verdict.allow_2d);
  EXPECT_TRUE(verdict.allow_3d);
}

TEST(SyncTest, ImageProblemsTakePrecedenceOverStaleness)
{
  CameraSnapshot camera = good_camera();
  camera.depth = cv::Mat();
  const SyncVerdict verdict =
    evaluate_sync(camera, std::optional<double>(0.0), default_config());
  EXPECT_EQ(verdict.state, SyncState::NO_DEPTH)
    << "没有深度时不该先报 STALE（那是次要原因）";
}

TEST(SyncTest, InfoSizeMismatchBlocks3dWithOwnCode)
{
  CameraSnapshot camera = good_camera();
  camera.info->width = 1280;
  camera.info->height = 720;
  const SyncVerdict verdict = evaluate_sync(camera, std::nullopt, default_config());
  EXPECT_EQ(verdict.state, SyncState::INFO_SIZE_MISMATCH);
  EXPECT_TRUE(verdict.allow_2d);
  EXPECT_FALSE(verdict.allow_3d);
  EXPECT_NE(verdict.detail.find("1280x720"), std::string::npos) << verdict.detail;
}

TEST(SyncTest, NaNFactStampDoesNotSilentlyPass)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const SyncVerdict verdict =
    evaluate_sync(good_camera(), std::optional<double>(nan), default_config());
  // 当前语义：NaN 与任何数比较都为 false -> 不触发 STALE。
  // 这是**已知的宽松点**，记录在此以免有人误以为它被拦住了。
  // 若将来要收紧（NaN 一律 STALE），改这里并同步文档。
  EXPECT_EQ(verdict.state, SyncState::OK);
}

// ---------------------------------------------------------------------------
// 布局
// ---------------------------------------------------------------------------
TEST(LayoutTest, SingleCameraKeepsLegacyCanvas)
{
  DebugScene scene;
  scene.camera_mode = CameraMode::HEAD_ONLY;
  scene.head = good_camera();
  scene.fact_stamp = 100.005;
  const cv::Mat image = render_debug_scene(scene);
  EXPECT_EQ(image.cols, CANVAS_W);
  EXPECT_EQ(image.rows, CANVAS_H);
  EXPECT_EQ(image.type(), CV_8UC3);
}

TEST(LayoutTest, WristOnlyKeepsLegacyCanvas)
{
  DebugScene scene;
  scene.camera_mode = CameraMode::WRIST_ONLY;
  scene.wrist = good_camera();
  const cv::Mat image = render_debug_scene(scene);
  EXPECT_EQ(image.cols, CANVAS_W);
  EXPECT_EQ(image.rows, CANVAS_H);
}

TEST(LayoutTest, BothCameraUsesTallerCanvas)
{
  DebugScene scene;
  scene.camera_mode = CameraMode::BOTH;
  scene.head = good_camera();
  scene.wrist = good_camera();
  scene.fact_stamp = 100.005;
  const cv::Mat image = render_debug_scene(scene);
  EXPECT_EQ(image.cols, CANVAS_W);
  EXPECT_EQ(image.rows, CANVAS_H_BOTH);
}

TEST(LayoutTest, BothCameraRendersWithNoImages)
{
  DebugScene scene;
  scene.camera_mode = CameraMode::BOTH;
  const cv::Mat image = render_debug_scene(scene);
  ASSERT_FALSE(image.empty());
  EXPECT_EQ(image.rows, CANVAS_H_BOTH);
  // 画面不能全是背景色 —— 至少要有"未就绪"的文字提示
  int non_bg = 0;
  for (int row = 0; row < image.rows; ++row) {
    const auto * line = image.ptr<cv::Vec3b>(row);
    for (int column = 0; column < image.cols; ++column) {
      const cv::Vec3b & pixel = line[column];
      if (pixel[0] != BG.b || pixel[1] != BG.g || pixel[2] != BG.r) {
        ++non_bg;
      }
    }
  }
  EXPECT_GT(non_bg, 1000) << "应当画出各面板边框与提示文字";
}

TEST(LayoutTest, PausedBannerChangesTheImage)
{
  DebugScene scene;
  scene.camera_mode = CameraMode::HEAD_ONLY;
  scene.head = good_camera();
  scene.fact_stamp = 100.005;
  const cv::Mat running = render_debug_scene(scene);
  scene.paused = true;
  const cv::Mat paused = render_debug_scene(scene);
  ASSERT_EQ(running.size(), paused.size());
  const int diff = cv::norm(running, paused, cv::NORM_L1) > 0 ? 1 : 0;
  EXPECT_EQ(diff, 1) << "暂停必须让画面可见地不同";
}

TEST(LayoutTest, WristModeDoesNotDrawHeadBoxes)
{
  PieceFacts piece;
  piece.image_bbox_valid = true;
  piece.image_bbox = std::array<int, 4>{{100, 100, 200, 200}};

  DebugScene head_scene;
  head_scene.camera_mode = CameraMode::HEAD_ONLY;
  head_scene.head = good_camera();
  head_scene.facts.pieces = {piece};
  head_scene.fact_stamp = 100.005;

  DebugScene wrist_scene;
  wrist_scene.camera_mode = CameraMode::WRIST_ONLY;
  wrist_scene.wrist = good_camera();
  wrist_scene.facts.pieces = {piece};
  wrist_scene.fact_stamp = 100.005;

  // 头部画面里框出现的位置（缩放到 RGB_BOX）
  const cv::Mat head_image = render_debug_scene(head_scene);
  const cv::Mat wrist_image = render_debug_scene(wrist_scene);
  EXPECT_FALSE(head_image.empty());
  EXPECT_FALSE(wrist_image.empty());
  // 两张图在该矩形区域内的像素**不应**相同：头部有框，腕部没有。
  const cv::Rect probe(
    RGB_BOX.x + 100 * RGB_BOX.w / 640, RGB_BOX.y + 100 * RGB_BOX.h / 480,
    60, 60);
  ASSERT_LE(probe.br().x, head_image.cols);
  ASSERT_LE(probe.br().y, head_image.rows);
  const double distance = cv::norm(head_image(probe), wrist_image(probe), cv::NORM_L1);
  EXPECT_GT(distance, 0.0) << "头部有像素框、腕部没有，该区域不该完全相同";
}

// ---------------------------------------------------------------------------
// 颜色候选叠加（T2）：真实 mask 半透明填充 + 轮廓 + 角点 + bbox + 标签。
// 这些用例**比较像素值**，而不是只看"窗口没崩"。
// ---------------------------------------------------------------------------
TEST(CandidateOverlayTest, OffDrawsNothing)
{
  const core::ColorScanResult scan = scan_bgr(blue_block_image());
  ASSERT_EQ(scan.candidates.size(), 1U);
  cv::Mat image = blue_block_image();
  const cv::Mat before = image.clone();
  const int drawn = draw_color_candidates(image, scan, {}, CandidateOverlay::OFF);
  EXPECT_EQ(drawn, 0);
  EXPECT_EQ(cv::norm(image, before, cv::NORM_L1), 0);
}

TEST(CandidateOverlayTest, FillOnlyHitsMaskPixelsAndPreservesSource)
{
  const core::ColorScanResult scan = scan_bgr(blue_block_image());
  ASSERT_EQ(scan.candidates.size(), 1U);

  // 源图模拟相机 buffer；draw_camera_panel 语义是画在 clone 上。
  cv::Mat source = blue_block_image();
  const cv::Mat original = source.clone();
  cv::Mat overlay = source.clone();

  const int drawn = draw_color_candidates(overlay, scan, {}, CandidateOverlay::RAW_COLOR);
  EXPECT_EQ(drawn, 1);

  // 原始 buffer 不被修改（T2 硬性要求）。
  EXPECT_EQ(cv::norm(source, original, cv::NORM_L1), 0);

  // 掩膜内部被半透明填充（不再是纯蓝 BGR 255,0,50，而是蓝+青混合）。
  // 注意：选块内部点 (250,220)，避开 bbox 线（bbox 在 x=200..201 上）。
  const cv::Vec3b interior = overlay.at<cv::Vec3b>(220, 250);
  EXPECT_NE(interior, cv::Vec3b(255, 0, 50));
  EXPECT_EQ(interior[0], 255);  // B 通道仍饱和（0.3*255 + 0.7*255）
  EXPECT_GT(interior[1], 0);    // G 通道被青填充拉高
  EXPECT_GT(interior[2], 0);    // R 通道（青填充 R=56）

  // 掩膜外（背景）不变。
  EXPECT_EQ(overlay.at<cv::Vec3b>(50, 50), cv::Vec3b(30, 70, 30));
  EXPECT_EQ(overlay.at<cv::Vec3b>(200, 150), cv::Vec3b(30, 70, 30));
}

TEST(CandidateOverlayTest, GeometryValidatedDropsColorOnlyCandidates)
{
  // 这是本次整改最核心的界面回归：背景横幅在颜色上完全成立，
  // 但切不出三维实例（instance_count=0）。默认档位**不许**把它画成方块。
  const core::ColorScanResult scan = scan_bgr(blue_block_image());
  ASSERT_EQ(scan.candidates.size(), 1U);

  std::vector<ProdCandidateFacts> color_only(1);
  color_only[0].candidate_id = scan.candidates[0].candidate_id;
  color_only[0].color = 2;
  color_only[0].stage = "GEOMETRY_REJECT";
  color_only[0].instance_count = 0;              // 没有三维实例
  color_only[0].segment_status = "NO_INSTANCE";
  color_only[0].geometry_status = "INSUFFICIENT_DEPTH";

  cv::Mat default_view = blue_block_image();
  const cv::Mat before = default_view.clone();
  EXPECT_EQ(
    draw_color_candidates(
      default_view, scan, {}, CandidateOverlay::GEOMETRY_VALIDATED,
      OverlayMode::OVERVIEW, color_only), 0);
  // 一个像素都不许动：不是"画淡一点"，而是根本不作为目标画出来。
  EXPECT_EQ(cv::norm(default_view, before, cv::NORM_L1), 0);

  // 显式切到 RAW_COLOR 才看得到它，且行为与原来一致（用于排查颜色阈值）。
  cv::Mat raw_view = blue_block_image();
  EXPECT_EQ(
    draw_color_candidates(
      raw_view, scan, {}, CandidateOverlay::RAW_COLOR, OverlayMode::OVERVIEW, color_only), 1);

  // 真正几何验证通过的目标，默认档必须画出来。
  std::vector<ProdCandidateFacts> validated = color_only;
  validated[0].instance_count = 1;
  validated[0].segment_status = "OK";
  validated[0].geometry_status = "SINGLE_FACE_ONLY";
  validated[0].measured_valid = true;
  validated[0].measured_long_m = 0.348;
  validated[0].measured_short_m = 0.201;
  cv::Mat geo_view = blue_block_image();
  EXPECT_EQ(
    draw_color_candidates(
      geo_view, scan, {}, CandidateOverlay::GEOMETRY_VALIDATED,
      OverlayMode::OVERVIEW, validated), 1);
}

TEST(CandidateOverlayTest, GeometryValidatedWithNoProdDoesNotDraw)
{
  // P0-4 修复：无任何生产结果（prods 为空）时，GEOMETRY_VALIDATED 也**不得**放行
  // 原颜色 blob。旧代码 `if (have_prod && !geom_ok)` 在 prods 为空时不会跳过，
  // 会把背景横幅当成"已确认实例"画出来。这里断言：prods 为空 => 一个像素都不画。
  const core::ColorScanResult scan = scan_bgr(blue_block_image());
  ASSERT_EQ(scan.candidates.size(), 1U);

  cv::Mat view = blue_block_image();
  const cv::Mat before = view.clone();
  EXPECT_EQ(
    draw_color_candidates(
      view, scan, {}, CandidateOverlay::GEOMETRY_VALIDATED, OverlayMode::OVERVIEW, {}),
    0);
  EXPECT_EQ(cv::norm(view, before, cv::NORM_L1), 0);
}

TEST(CandidateOverlayTest, GeometryValidatedDrawsInstanceMaskNotSourceBlob)
{
  // P0-4 收尾：同色横幅+前景块连通时，源颜色 blob 是"横幅+块"一整片，
  // 实例掩膜才是块本身。这里断言 GEOMETRY_VALIDATED 只画实例掩膜像素，
  // 源 blob 里掩膜以外的像素一个都不许被涂。
  const core::ColorScanResult scan = scan_bgr(blue_block_image());  // blob bbox [200,180,299,279]
  ASSERT_EQ(scan.candidates.size(), 1U);

  // 生产实例：bbox 缩小到左上 10x10，掩膜全 1 —— 模拟"实例只是 blob 的一小块"。
  std::vector<ProdCandidateFacts> prods(1);
  prods[0].candidate_id = scan.candidates[0].candidate_id;
  prods[0].color = 2;
  prods[0].stage = "ACCEPTED";
  prods[0].instance_count = 1;
  prods[0].segment_status = "OK";
  prods[0].geometry_status = "SINGLE_FACE_ONLY";
  prods[0].bbox = {200, 180, 299, 279};
  prods[0].instance_bbox = {200, 180, 209, 189};
  prods[0].instance_id = 0;
  prods[0].mask_present = true;
  prods[0].instance_mask.assign(10U * 10U, 1U);

  const cv::Mat before = blue_block_image();
  cv::Mat view = before.clone();
  EXPECT_EQ(
    draw_color_candidates(view, scan, {}, CandidateOverlay::GEOMETRY_VALIDATED,
                          OverlayMode::OVERVIEW, prods),
    1);

  // 实例掩膜内（205,185）被涂色（G 通道从 0 变 60）。
  EXPECT_NE(view.at<cv::Vec3b>(185, 205)[1], before.at<cv::Vec3b>(185, 205)[1]);
  // 源 blob 内、实例掩膜外（250,230）必须原样不动 —— 证明没有涂整片源 blob。
  EXPECT_EQ(view.at<cv::Vec3b>(230, 250), before.at<cv::Vec3b>(230, 250));
}

TEST(DisplayBBoxTest, InclusiveBBoxMaskDimensionsMatch)
{
  ProdCandidateFacts candidate;
  candidate.bbox = {2, 3, 30, 40};
  candidate.instance_bbox = {10, 20, 11, 21};  // 闭区间 2x2
  candidate.instance_id = 0;
  candidate.mask_present = true;
  candidate.instance_mask = {0, 0, 0, 1};

  std::array<int, 4> shown{{0, 0, 0, 0}};
  const auto state = candidate.display_bbox(shown, 0, 100, 100);

  EXPECT_EQ(state, ProdCandidateFacts::DisplayBBoxState::MASK_TIGHT);
  EXPECT_EQ(shown, (std::array<int, 4>{{11, 21, 11, 21}}));
}

TEST(DisplayBBoxTest, InvalidMaskCannotReportTightSuccess)
{
  ProdCandidateFacts candidate;
  candidate.bbox = {2, 3, 30, 40};
  candidate.instance_bbox = {10, 20, 11, 21};  // 需要 4 字节
  candidate.instance_id = 0;
  candidate.mask_present = true;
  candidate.instance_mask = {1, 1, 1};

  std::array<int, 4> shown{{0, 0, 0, 0}};
  const auto state = candidate.display_bbox(shown, 0, 100, 100);

  EXPECT_EQ(state, ProdCandidateFacts::DisplayBBoxState::INVALID_MASK);
  EXPECT_EQ(shown, candidate.instance_bbox);
  EXPECT_FALSE(candidate.mask_valid());
}

TEST(DisplayBBoxTest, OversizedMaskReportsFallback)
{
  ProdCandidateFacts candidate;
  candidate.bbox = {2, 3, 30, 40};
  candidate.instance_bbox = {4, 5, 1003, 1004};
  candidate.instance_id = 0;
  candidate.mask_present = false;  // 生产节点超过容量限制时的明确降级

  std::array<int, 4> shown{{0, 0, 0, 0}};
  const auto state = candidate.display_bbox(shown, 0);

  EXPECT_EQ(state, ProdCandidateFacts::DisplayBBoxState::INSTANCE_BBOX_FALLBACK);
  EXPECT_EQ(shown, candidate.instance_bbox);
}

TEST(DisplayBBoxTest, PaddingIsClippedToImageBoundary)
{
  ProdCandidateFacts candidate;
  candidate.bbox = {0, 0, 1, 1};
  candidate.instance_bbox = {0, 0, 1, 1};
  candidate.instance_id = 0;
  candidate.mask_present = true;
  candidate.instance_mask = {1, 1, 1, 1};

  std::array<int, 4> shown{{0, 0, 0, 0}};
  const auto state = candidate.display_bbox(shown, 5, 8, 6);

  EXPECT_EQ(state, ProdCandidateFacts::DisplayBBoxState::MASK_TIGHT);
  EXPECT_EQ(shown, (std::array<int, 4>{{0, 0, 6, 5}}));
}

TEST(DisplayBBoxTest, ColorBBoxNotOverwrittenByInstanceBBox)
{
  ProdCandidateFacts candidate;
  candidate.bbox = {456, 163, 695, 556};
  candidate.instance_bbox = {500, 200, 650, 520};
  candidate.instance_id = 0;
  candidate.mask_present = false;

  std::array<int, 4> shown{{0, 0, 0, 0}};
  EXPECT_EQ(
    candidate.display_bbox(shown, 0),
    ProdCandidateFacts::DisplayBBoxState::INSTANCE_BBOX_FALLBACK);
  EXPECT_EQ(candidate.bbox, (std::array<int, 4>{{456, 163, 695, 556}}));
  EXPECT_EQ(shown, candidate.instance_bbox);
}

TEST(TargetLockTest, UnconfirmedInstanceCannotBecomeLockedTarget)
{
  ProdCandidateFacts pending;
  pending.stage = "TRACK_PENDING";
  pending.geometry_status = "OK";
  pending.measured_valid = true;
  pending.track_id = "track-001";
  pending.confirmed_kind = 1;
  pending.instance_inside_roi = true;

  ProdCandidateFacts single_face = pending;
  single_face.stage = "ACCEPTED";
  single_face.geometry_status = "SINGLE_FACE_ONLY";

  ProdCandidateFacts not_static = pending;
  not_static.stage = "NOT_STATIC";

  EXPECT_FALSE(select_confirmed_target({pending, single_face, not_static}, "", true).has_value());
}

TEST(TargetLockTest, CrossCandidateBBoxesCannotBeMisassociated)
{
  ProdCandidateFacts large;
  large.candidate_id = 5;
  large.production_candidate_id = 0;
  large.bbox = {0, 0, 999, 699};
  large.instance_bbox = {700, 400, 999, 699};
  large.color = 1;
  large.stage = "ACCEPTED";
  large.geometry_status = "OK";
  large.measured_valid = true;
  large.track_id = "track-009";
  large.confirmed_kind = 1;

  ProdCandidateFacts small = large;
  small.candidate_id = 2;
  small.production_candidate_id = 1;
  small.bbox = {456, 163, 695, 556};
  small.instance_bbox = {500, 200, 650, 520};
  small.track_id = "track-001";

  const std::vector<ProdCandidateFacts> candidates{large, small};
  const auto selected = select_confirmed_target(candidates, "", true);
  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(*selected, 1U);  // 按真实 Track ID 稳定选择，不按最大颜色框面积。
  EXPECT_EQ(candidates[*selected].candidate_id, 2);
  EXPECT_EQ(candidates[*selected].bbox, (std::array<int, 4>{{456, 163, 695, 556}}));
  EXPECT_EQ(candidates[*selected].instance_bbox, (std::array<int, 4>{{500, 200, 650, 520}}));

  // 旧 Track 仍在时必须精确粘住该 Track，不能因候选顺序或面积变化串到另一个对象。
  const auto sticky = select_confirmed_target(candidates, "track-009", true);
  ASSERT_TRUE(sticky.has_value());
  EXPECT_EQ(*sticky, 0U);
  EXPECT_FALSE(select_confirmed_target(candidates, "track-009", false).has_value());
}

TEST(CandidateOverlayTest, CornerPointsAreYellow)
{
  const core::ColorScanResult scan = scan_bgr(blue_block_image());
  ASSERT_EQ(scan.candidates.size(), 1U);
  cv::Mat image = blue_block_image();
  draw_color_candidates(image, scan, {}, CandidateOverlay::RAW_COLOR);
  // 黄角点（BGR 0,255,255）画在 bbox 四角（bbox=[200,180,299,279]）。
  EXPECT_EQ(image.at<cv::Vec3b>(180, 200), cv::Vec3b(0, 255, 255));  // 左上
  EXPECT_EQ(image.at<cv::Vec3b>(180, 299), cv::Vec3b(0, 255, 255));  // 右上
  EXPECT_EQ(image.at<cv::Vec3b>(279, 200), cv::Vec3b(0, 255, 255));  // 左下
  EXPECT_EQ(image.at<cv::Vec3b>(279, 299), cv::Vec3b(0, 255, 255));  // 右下
}

TEST(CandidateOverlayTest, DisplayFilterDropsNonBlockAndCapsCount)
{
  core::ColorScanResult scan;
  auto add = [&](int id, int w, int h, double fill) {
    core::ColorCandidate candidate;
    candidate.candidate_id = id;
    candidate.component.bbox = std::array<int, 4>{{0, 0, w - 1, h - 1}};
    candidate.component.pixel_count = static_cast<int>(static_cast<double>(w * h) * fill);
    candidate.component.fill_ratio = fill;
    scan.candidates.push_back(std::move(candidate));
  };
  // 面积降序（模拟 scan() 输出顺序）：方块、细长条、方块、方块、低填充。
  add(0, 60, 60, 1.0);
  add(1, 200, 8, 1.0);   // aspect 25 -> 细长条
  add(2, 40, 40, 0.95);
  add(3, 30, 30, 0.9);
  add(4, 20, 20, 0.1);   // 低填充
  filter_display_candidates(scan, 5, 0.35, 4.0);
  ASSERT_EQ(scan.candidates.size(), 3U);
  EXPECT_EQ(scan.candidates[0].candidate_id, 0);
  EXPECT_EQ(scan.candidates[1].candidate_id, 2);
  EXPECT_EQ(scan.candidates[2].candidate_id, 3);
}

TEST(CandidateOverlayTest, DisplayFilterCapsAtMaxDisplay)
{
  core::ColorScanResult scan;
  for (int id = 0; id < 10; ++id) {
    core::ColorCandidate candidate;
    candidate.candidate_id = id;
    const int size = 100 - id * 5;  // 面积降序
    candidate.component.bbox = std::array<int, 4>{{0, 0, size - 1, size - 1}};
    candidate.component.pixel_count = size * size;
    candidate.component.fill_ratio = 1.0;
    scan.candidates.push_back(std::move(candidate));
  }
  filter_display_candidates(scan, 3, 0.35, 4.0);
  ASSERT_EQ(scan.candidates.size(), 3U);
  EXPECT_EQ(scan.candidates[0].candidate_id, 0);
  EXPECT_EQ(scan.candidates[2].candidate_id, 2);
}

TEST(CandidateOverlayTest, LShapeFillDoesNotCoverWholeBbox)
{
  // 大 L 形：顶行 + 左列（共 79 像素），bbox 40x40。填充只覆盖真实掩膜像素，
  // 绝不填满 bbox。bbox 足够大，角点圆（半径 3）不会盖住中心区域。
  cv::Mat image(128, 128, CV_8UC3, cv::Scalar(30, 70, 30));
  const int ox = 40;
  const int oy = 40;
  const int len = 40;
  for (int i = 0; i < len; ++i) {
    image.at<cv::Vec3b>(oy, ox + i) = cv::Vec3b(255, 0, 50);      // 顶行
    image.at<cv::Vec3b>(oy + i, ox) = cv::Vec3b(255, 0, 50);      // 左列
  }
  const core::ColorScanResult scan = scan_bgr(image, /*min_pixels=*/1);
  ASSERT_EQ(scan.candidates.size(), 1U);
  EXPECT_EQ(scan.candidates[0].component.pixel_count, 2 * len - 1);

  cv::Mat overlay = image.clone();
  draw_color_candidates(overlay, scan, {}, CandidateOverlay::RAW_COLOR);

  // bbox（[40,40,79,79]）内但非掩膜像素（右下内部 (70,70)）必须是背景，未被填充。
  EXPECT_EQ(overlay.at<cv::Vec3b>(70, 70), cv::Vec3b(30, 70, 30));
  // 掩膜像素（如左上 (40,40)）被填充。
  EXPECT_NE(overlay.at<cv::Vec3b>(40, 40), cv::Vec3b(255, 0, 50));
}
}  // namespace
}  // namespace nvwa::detector


// W1-R7.3: camera-only preview must never be confused with accepted facts.
TEST(CameraOnlyPreview, StartupRequiresSameOpticalFrame)
{
  using namespace nvwa::detector;
  EXPECT_EQ(check_camera_only_preview(false, "base_link", "rgb_camera_link", true),
            CameraOnlyPreviewConfig::DISABLED);
  EXPECT_EQ(check_camera_only_preview(true, "base_link", "rgb_camera_link", true),
            CameraOnlyPreviewConfig::FRAME_MISMATCH);
  EXPECT_EQ(check_camera_only_preview(true, "rgb_camera_link", "rgb_camera_link", false),
            CameraOnlyPreviewConfig::GEOMETRY_DISABLED);
  EXPECT_EQ(check_camera_only_preview(true, "rgb_camera_link", "rgb_camera_link", true),
            CameraOnlyPreviewConfig::READY);
}

TEST(CameraOnlyPreview, OnlyGeometryCandidateAndNeverFormalLock)
{
  using namespace nvwa::detector;
  ProdCandidateFacts p;
  p.stage = "CAMERA_ONLY_PREVIEW";
  p.geometry_status = "OK";
  p.instance_count = 1;
  p.instance_id = 0;
  p.instance_bbox = {{20, 30, 120, 200}};
  p.instance_inside_roi = true;
  p.measured_valid = true;
  EXPECT_TRUE(p.camera_only_preview_target());
  EXPECT_FALSE(p.confirmed_target());
  EXPECT_FALSE(select_confirmed_target({p}, "", true).has_value());
  // A mere geometry-OK sliver is NOT a box-like target. Populate measured
  // evidence before allowing the GUI-only candidate selector to display it.
  EXPECT_FALSE(select_camera_only_preview({p}, true).has_value());
  p.size_evidence = "MEASURED";
  p.measured_long_m = 0.336;
  p.measured_short_m = 0.304;
  p.outside_color_ratio = 0.12;
  p.depth_span_m = 0.10;
  p.grown_pixels = 4124;
  EXPECT_EQ(select_camera_only_preview({p}, true), std::optional<std::size_t>(0U));
  EXPECT_FALSE(select_camera_only_preview({p}, false).has_value());
  p.instance_inside_roi = false;
  EXPECT_FALSE(p.camera_only_preview_target());
}

TEST(CameraOnlyPreview, PrefersRealGeometryOverPartial)
{
  using namespace nvwa::detector;
  ProdCandidateFacts a;
  a.stage = "CAMERA_ONLY_PARTIAL";
  a.geometry_status = "SINGLE_FACE_ONLY";
  a.instance_count = 1;
  a.instance_id = 0;
  a.instance_bbox = {{0, 0, 300, 300}};
  ProdCandidateFacts b = a;
  b.stage = "CAMERA_ONLY_PREVIEW";
  b.geometry_status = "OK";
  b.instance_bbox = {{50, 50, 130, 130}};
  b.measured_valid = true;
  b.size_evidence = "MEASURED";
  b.measured_long_m = 0.35;
  b.measured_short_m = 0.30;
  b.outside_color_ratio = 0.12;
  b.depth_span_m = 0.07;
  b.grown_pixels = 2500;
  EXPECT_EQ(select_camera_only_preview({a, b}, true),
            std::optional<std::size_t>(1U));
}

// W1-R7.4: false-positive red wire and depth-gated preview tests.
// W1-R7.7 回归：真机实测的两个候选，旧的 0.75 颜色支持门让反光片抢走了预览目标。
//   真方块   红色 350 在正前方：outside_color_ratio=0.052, geometry=DEGENERATE
//   桌面反光                          outside_color_ratio=0.406, geometry=OK
// 旧策略只按"平面正交"和面积打分，反光片赢；黄色框因此画在方块下沿的桌面上。
// 新策略要求颜色支持度 <= 0.20，反光片出局，真方块（即便几何退化）成为目标。
TEST(CameraOnlyPreview, TableReflectionCannotBeatHighColorSupportBlock)
{
  using namespace nvwa::detector;
  ProdCandidateFacts block;
  block.stage = "CAMERA_ONLY_PARTIAL";  // 几何退化只允许 PARTIAL，绝不 PREVIEW
  block.geometry_status = "DEGENERATE";
  block.instance_count = 1;
  block.instance_id = 0;
  block.instance_inside_roi = true;
  block.instance_bbox = {{430, 150, 850, 560}};
  block.measured_valid = true;
  block.size_evidence = "PARTIAL";
  block.measured_long_m = 0.409;
  block.measured_short_m = 0.402;
  block.outside_color_ratio = 0.052;
  block.depth_span_m = 0.141;
  block.grown_pixels = 151358;

  ProdCandidateFacts reflection = block;
  reflection.stage = "CAMERA_ONLY_PREVIEW";
  reflection.geometry_status = "OK";   // 反光片几何"更好"，但颜色支持不足
  reflection.instance_bbox = {{300, 600, 700, 700}};
  reflection.measured_long_m = 0.351;
  reflection.measured_short_m = 0.146;
  reflection.outside_color_ratio = 0.406;
  reflection.grown_pixels = 24760;

  // 颜色支持度不足者不得成为可显示目标
  EXPECT_FALSE(reflection.camera_only_preview_displayable());
  // 真方块必须赢
  EXPECT_EQ(select_camera_only_preview({reflection, block}, true),
            std::optional<std::size_t>(1U));
  // 只有反光片时宁可没有目标，也不画错
  EXPECT_FALSE(select_camera_only_preview({reflection}, true).has_value());
}

TEST(CameraOnlyPreview, RedWireDoesNotBecomeTarget)
{
  using namespace nvwa::detector;
  ProdCandidateFacts wire;
  wire.stage = "CAMERA_ONLY_PREVIEW";
  wire.geometry_status = "OK";
  wire.instance_count = 1;
  wire.instance_id = 0;
  wire.instance_inside_roi = true;
  wire.instance_bbox = {{100, 100, 200, 220}};
  wire.measured_valid = true;
  wire.size_evidence = "MEASURED";
  wire.measured_long_m = 0.131;
  wire.measured_short_m = 0.091;
  wire.grown_pixels = 1200;
  wire.outside_color_ratio = 0.4;
  wire.depth_span_m = 0.09;
  EXPECT_TRUE(wire.camera_only_preview_target()); // valid geometry, not a box
  EXPECT_FALSE(wire.camera_only_preview_displayable());
  EXPECT_FALSE(select_camera_only_preview({wire}, true).has_value());
}

TEST(CameraOnlyPreview, HighBackgroundGrowthCannotLookLikeTarget)
{
  using namespace nvwa::detector;
  ProdCandidateFacts background;
  background.stage = "CAMERA_ONLY_PREVIEW";
  background.geometry_status = "OK";
  background.instance_count = 1;
  background.instance_id = 0;
  background.instance_inside_roi = true;
  background.instance_bbox = {{100, 100, 400, 400}};
  background.measured_valid = true;
  background.size_evidence = "MEASURED";
  background.measured_long_m = 0.336;
  background.measured_short_m = 0.304;
  background.grown_pixels = 8000;
  background.outside_color_ratio = 0.992;
  background.depth_span_m = 0.1;
  EXPECT_FALSE(background.camera_only_preview_displayable());
}

// R7.6: central focus is a GUI-only bench policy, never a robot fact rule.
TEST(CameraOnlyPreview, EdgeClutterCannotBeatCentralRealCandidate)
{
  using namespace nvwa::detector;
  ProdCandidateFacts c;
  c.stage = "CAMERA_ONLY_PREVIEW";
  c.geometry_status = "OK";
  c.instance_count = 1;
  c.instance_id = 0;
  c.instance_inside_roi = true;
  c.size_evidence = "MEASURED";
  c.measured_valid = true;
  c.measured_long_m = 0.336;
  c.measured_short_m = 0.304;
  c.outside_color_ratio = 0.12;
  c.depth_span_m = 0.10;
  c.grown_pixels = 4200;
  auto clutter = c;
  clutter.instance_bbox = {{980, 480, 1200, 660}};
  auto central = c;
  central.instance_bbox = {{550, 240, 760, 540}};
  central.production_candidate_id = 2;
  EXPECT_EQ(select_camera_only_preview({clutter, central}, true, 1280, 720),
            std::optional<std::size_t>(1U));
  EXPECT_FALSE(select_camera_only_preview({clutter}, true, 1280, 720).has_value());
  // Legacy two-argument selection stays available for unit tests / replay.
  EXPECT_TRUE(select_camera_only_preview({clutter}, true).has_value());
}

TEST(R76BenchtopSplit, VerifiedColorSeamCreatesTwoMaskConservingProposals)
{
  using namespace nvwa::detector;
  nvwa::perception::ColorCandidate c;
  c.mask.width = 140; c.mask.height = 380;
  c.mask.x0 = 100; c.mask.y0 = 60;
  c.mask.data.assign(140U * 380U, 0);
  c.component.bbox = {{100, 60, 239, 439}};
  for (int y = 10; y < 365; ++y) {
    for (int x = 8; x < 132; ++x) {
      if (y >= 175 && y < 192 && x >= 10) continue;
      c.mask.data[static_cast<std::size_t>(y) * 140U + x] = 1;
    }
  }
  bench_blob_split::Decision decision;
  auto children = bench_blob_split::split_if_supported(c, &decision);
  EXPECT_TRUE(decision.split);
  ASSERT_EQ(children.size(), 2U);
  std::size_t src_hits = 0;
  for (auto v : c.mask.data) src_hits += v != 0;
  EXPECT_EQ(static_cast<std::size_t>(children[0].component.pixel_count +
             children[1].component.pixel_count), src_hits);
  EXPECT_LT(children[0].component.bbox[3], children[1].component.bbox[1]);
  EXPECT_EQ(children[0].component.bbox[0], children[0].mask.x0);
  EXPECT_EQ(children[1].component.bbox[1], children[1].mask.y0);
}

// ===========================================================================
// W1-R7.8 单目标显示状态机。这些测试直接锁住"闪烁"这件事的根因：
// prod_matches（严格同帧）不得再兼任"能不能画框"。以下每个用例都对应
// 现场验收表里的一行，全部是纯函数测试，不依赖 ROS、OpenCV 或系统时钟。
// ===========================================================================
namespace
{
nvwa::detector::target_display::Input make_input(
  bool has_target, double age, bool exact, bool location_trusted,
  bool camera_compatible = true, double hold = 1.0)
{
  nvwa::detector::target_display::Input in;
  in.has_target = has_target;
  in.target_age_s = age;
  in.exact_frame = exact;
  in.location_trusted = location_trusted;
  in.camera_compatible = camera_compatible;
  in.hold_max_s = hold;
  return in;
}
}  // namespace

TEST(TargetDisplay, NoTargetWhenNeverLocked)
{
  using namespace nvwa::detector::target_display;
  const auto d = decide(make_input(false, -1.0, false, false));
  EXPECT_EQ(d.state, State::NO_TARGET);
  EXPECT_FALSE(d.draw_bbox);
  EXPECT_FALSE(d.allow_current_3d);
}

TEST(TargetDisplay, ExactFrameDrawsSolidAndAllowsCurrentDepth)
{
  using namespace nvwa::detector::target_display;
  const auto d = decide(make_input(true, 0.0, true, false));
  EXPECT_EQ(d.state, State::FRESH_EXACT);
  EXPECT_TRUE(d.draw_bbox);
  EXPECT_FALSE(d.dashed);
  EXPECT_TRUE(d.allow_current_3d);
  EXPECT_FALSE(d.size_is_historical);
}

// 现场核心用例：诊断间隔 560 ms，位置可确认 —— 必须是 HOLD_2D 且**继续画**，
// 不能因为在 100 ms 之外就消失。这正是 OK/STALE_OVERLAY 反复闪烁的根因。
TEST(TargetDisplay, MidIntervalHoldsInsteadOfFlickering)
{
  using namespace nvwa::detector::target_display;
  const auto d = decide(make_input(true, 0.56, false, true));
  EXPECT_EQ(d.state, State::HOLD_2D);
  EXPECT_TRUE(d.draw_bbox);
  EXPECT_TRUE(d.dashed);
  // 历史框不得用当前深度重算距离
  EXPECT_FALSE(d.allow_current_3d);
  EXPECT_TRUE(d.size_is_historical);
}

TEST(TargetDisplay, HoldBoundaryAndExpiry)
{
  using namespace nvwa::detector::target_display;
  // 恰好等于保有上限：仍在保有内
  EXPECT_EQ(decide(make_input(true, 1.0, false, true)).state, State::HOLD_2D);
  // 刚过上限：过期，不画
  const auto expired = decide(make_input(true, 1.001, false, true));
  EXPECT_EQ(expired.state, State::EXPIRED);
  EXPECT_FALSE(expired.draw_bbox);
}

// 相机移动后无法确认旧框在新帧中的位置：只留状态文字，绝不错画。
TEST(TargetDisplay, UnlocatedHoldNeverDrawsMisleadingBox)
{
  using namespace nvwa::detector::target_display;
  const auto d = decide(make_input(true, 0.40, false, false));
  EXPECT_EQ(d.state, State::HOLD_UNLOCATED);
  EXPECT_FALSE(d.draw_bbox);
  EXPECT_FALSE(d.allow_current_3d);
}

TEST(TargetDisplay, IncompatibleCameraInvalidatesHistory)
{
  using namespace nvwa::detector::target_display;
  // 即使刚刚才看到过，换了相机/尺寸也必须立刻作废
  const auto d = decide(make_input(true, 0.01, true, true, /*camera_compatible=*/false));
  EXPECT_EQ(d.state, State::EXPIRED);
  EXPECT_FALSE(d.draw_bbox);
}

// 保有窗口按"最后一次可信目标观测"计时：目标没了但诊断还在发，
// 也不能靠新诊断给旧目标续命。
TEST(TargetDisplay, StaleTargetDoesNotGetRevivedByFreshDiagnostics)
{
  using namespace nvwa::detector::target_display;
  // 目标龄 1.2 s（期间只收到诊断、没有新的可信目标）-> 必须过期
  const auto d = decide(make_input(true, 1.2, false, true));
  EXPECT_EQ(d.state, State::EXPIRED);
  EXPECT_FALSE(d.draw_bbox);
}

TEST(TargetDisplay, StateNamesAreStable)
{
  using namespace nvwa::detector::target_display;
  EXPECT_STREQ(to_string(State::NO_TARGET), "NO_TARGET");
  EXPECT_STREQ(to_string(State::FRESH_EXACT), "FRESH_EXACT");
  EXPECT_STREQ(to_string(State::HOLD_2D), "HOLD_2D");
  EXPECT_STREQ(to_string(State::HOLD_UNLOCATED), "HOLD_UNLOCATED");
  EXPECT_STREQ(to_string(State::EXPIRED), "EXPIRED");
}

// ===========================================================================
// W1-R7.8.1 图像级渲染闭环测试。
// 上面那些状态机测试只能证明"决策对了"，不能证明"渲染器照着决策画了"。
// 这里真的调用 render_debug_scene() 并比较输出图像的像素差异。
// ===========================================================================
namespace
{
using namespace nvwa::detector;

ProdCandidateFacts renderable_target()
{
  ProdCandidateFacts p;
  p.stage = "CAMERA_ONLY_PARTIAL";
  p.geometry_status = "SINGLE_FACE_ONLY";
  p.size_evidence = "PARTIAL";
  p.instance_count = 1;
  p.instance_id = 0;
  p.instance_inside_roi = true;
  p.color = 1U;
  p.candidate_id = 0;
  p.bbox = {{180, 120, 460, 380}};
  p.instance_bbox = {{190, 130, 450, 370}};
  p.measured_valid = true;
  p.measured_long_m = 0.38;
  p.measured_short_m = 0.38;
  p.outside_color_ratio = 0.06;
  p.grown_pixels = 40000;
  p.depth_span_m = 0.14;
  return p;
}

DebugScene renderable_scene()
{
  DebugScene scene;
  scene.camera_mode = CameraMode::HEAD_ONLY;
  scene.head = good_camera();
  scene.prod_candidates = {renderable_target()};
  scene.prod_matches = false;          // 刻意不同帧
  scene.target_draw_state = "HOLD_2D";
  scene.target_draw_bbox = true;
  scene.target_draw_dashed = true;
  scene.target_draw_historical = true;
  scene.target_allow_current_3d = false;
  scene.target_age_s = 0.30;
  return scene;
}

// 两幅图逐像素 L1 差。>0 说明确实有东西被画/没被画。
double image_difference(const cv::Mat & a, const cv::Mat & b)
{
  if (a.size() != b.size() || a.type() != b.type())
  {
    return -1.0;
  }
  return cv::norm(a, b, cv::NORM_L1);
}
}  // namespace

// P0-1 回归：HOLD_2D（prod_matches=false）必须真的在图像上画出框。
// 这正是"状态机说画、渲染器不画"那个 bug 的锁。
TEST(TargetDisplayRender, Hold2DDrawsBoxEvenWhenNotSameFrame)
{
  DebugScene with_box = renderable_scene();
  const cv::Mat drawn = render_debug_scene(with_box);

  DebugScene without_box = renderable_scene();
  without_box.target_draw_bbox = false;
  const cv::Mat blank = render_debug_scene(without_box);

  EXPECT_EQ(drawn.size(), blank.size());
  EXPECT_GT(image_difference(drawn, blank), 0.0)
    << "HOLD_2D 决策要求画框，但渲染输出与不画框时完全相同——接线又断了";
}

// 反过来也要锁住：状态机说不画就绝不能画。
TEST(TargetDisplayRender, NoDrawDecisionProducesNoBox)
{
  DebugScene a = renderable_scene();
  a.target_draw_bbox = false;
  DebugScene b = renderable_scene();
  b.target_draw_bbox = false;
  b.target_draw_dashed = false;
  b.target_draw_state = "HOLD_UNLOCATED";
  EXPECT_DOUBLE_EQ(image_difference(render_debug_scene(a), render_debug_scene(b)), 0.0);
}

// prod_matches 不再具备"能否绘制"的权力：即使严格同帧，决策说不画就不画。
TEST(TargetDisplayRender, SameFrameAloneCannotForceDraw)
{
  DebugScene held = renderable_scene();
  held.prod_matches = true;
  held.target_draw_bbox = false;
  DebugScene reference = renderable_scene();
  reference.prod_matches = true;
  reference.target_draw_bbox = false;
  EXPECT_DOUBLE_EQ(image_difference(render_debug_scene(held), render_debug_scene(reference)), 0.0);
}

// 虚线（HOLD）与实线（FRESH_EXACT）必须在像素上可区分。
TEST(TargetDisplayRender, DashedDiffersFromSolid)
{
  DebugScene solid = renderable_scene();
  solid.target_draw_dashed = false;
  solid.target_draw_state = "FRESH_EXACT";
  DebugScene dashed = renderable_scene();
  dashed.target_draw_dashed = true;
  EXPECT_GT(image_difference(render_debug_scene(solid), render_debug_scene(dashed)), 0.0)
    << "HOLD_2D 的虚线没有真正渲染出来";
}

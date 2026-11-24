// 预处理：2D 候选区域 + ROI 点云滤波 + 深度图反投影。
//
// **顺序很关键**：2D 先决定"看哪里"，3D 只算那一点点。
// 848×480 全图点云做欧式聚类在 Python 里跑不到 20 Hz；ROI 裁剪后通常只剩 3–10 k 点，
// 平面/圆/球拟合都是毫秒级。这不是"优化"，而是"能不能实时"的分界。
//
// 两个类 + 两个自由函数
// --------------------
// * ImagePreprocessor：归一化色度 -> 连通域 -> 候选包围盒（供后续 ROI 裁剪）。
// * RoiCloudProcessor：对一个 ROI 内的点做 直通 -> 地面剔除 -> 体素 -> 离群点剔除。
// * depth_to_points：深度图 -> 相机光学系点云（只反投影 bbox 内的像素）。
// * points_in_projected_bbox：相机系点云按像素投影裁到 2D 包围盒内。
//
// **它们都不"找物体"**：ImagePreprocessor 只回答"画面上哪块像素可能是红/蓝"，
// RoiCloudProcessor 只清洗给定的点集。判"这是什么"是算子的事，
// 判"该看哪里"是视角规划器（view.hpp）的事。
//
// 关于 OpenCV 后端
// ---------------
// 2D 连通域**只保留 OpenCV 路径**（cv::connectedComponentsWithStats，connectivity=4）。
// Python 版另有一条纯 Python BFS 回退（同一帧慢约 170 倍），本移植不保留它：
// 一条实现比两条互相"对拍"的实现更安全 —— 对拍只能证明两条路径一致，不能证明它们对。
// 代价是 OpenCV 从"可选依赖"变成硬依赖，因此后端可用性在两处显式检查：
//   1. 编译期：CMakeLists 里 find_package(OpenCV REQUIRED COMPONENTS core imgproc)；
//   2. 运行期：opencv_backend_available() 在首次调用时真的跑一次连通域自检，
//      失败则 backend() 返回 "unavailable" 且 components() 返回空（**不抛异常穿出回调**）。
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/color.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

// ---------------------------------------------------------------------------
// 2D：色度连通域
// ---------------------------------------------------------------------------
struct ColorComponent {
  common::TeamColor color = common::TeamColor::UNKNOWN;
  std::array<int, 4> bbox{{0, 0, 0, 0}};
  int pixel_count = 0;
  std::array<double, 2> centroid_px{{0.0, 0.0}};
  double fill_ratio = 0.0;

  int area_px() const;
  double edge_px() const;
  bool contains(double x, double y, double margin = 3.0) const;
  std::array<int, 4> expanded(double ratio, int width, int height) const;
};

// ---------------------------------------------------------------------------
// 2D：可回溯候选扫描（调试/诊断用）
// ---------------------------------------------------------------------------
// 单候选的实际像素掩膜：bbox 相对坐标的二值图（1 = 该连通域命中）。
// 坐标原点(x0, y0)是掩膜左上角在**整幅图**中的位置，mask 宽高即 bbox 宽高。
struct ColorComponentMask {
  std::vector<std::uint8_t> data;
  int width = 0;
  int height = 0;
  int x0 = 0;
  int y0 = 0;

  bool empty() const { return data.empty(); }
  std::size_t count() const;
  // 整幅图坐标 -> 掩膜值；越界返回 false。
  bool at(int x, int y) const;
};

struct ColorCandidate {
  int candidate_id = -1;    // 本帧内唯一（0 起）
  std::string camera_id = "head";       // 相机来源（head/wrist），由 scan() 传入
  double capture_stamp_s = 0.0;         // 采集时刻（ImageFrame.stamp_s）
  std::string frame_id = "camera_link"; // 采集坐标系（ImageFrame.frame_id）
  int image_width = 0;
  int image_height = 0;
  std::array<int, 4> roi_pixels{{0, 0, 0, 0}};  // 本帧实际 ROI（像素，闭区间语义同 bbox）
  ColorComponent component;
  ColorComponentMask mask;
};

struct ColorScanStats {
  int roi_total_pixels = 0;
  int red_hit_pixels = 0;    // 色度判据原始命中（未按连通域大小过滤）
  int blue_hit_pixels = 0;
  int red_components_total = 0;   // 过滤前的连通域数
  int blue_components_total = 0;
  int rejected_too_small = 0;     // 因面积 < min_pixels 被拒的连通域数
};

struct ColorScanResult {
  // OK / NO_PIXELS / ROI_EMPTY / BACKEND_UNAVAILABLE
  std::string status = "OK";
  std::string backend;
  ColorScanStats stats;
  std::vector<ColorCandidate> candidates;  // 已接受（面积 >= min_pixels）
  std::vector<ColorCandidate> rejected;    // 被 min_pixels 拒绝（mask 置空，仅几何/面积）
};

// 全图色度命中计数（不含 ROI 裁剪）。
struct RawHitCounts {
  int red = 0;
  int blue = 0;
  int total_pixels = 0;
};

class ImagePreprocessor
{
public:
  ImagePreprocessor(
    const common::color::ChromaticityColorModel & color, std::vector<double> roi_normalized,
    int min_pixels, bool prefer_cv2 = true);

  std::string backend() const;

  static bool opencv_backend_available();

  std::vector<ColorComponent> components(const common::ImageFrame & frame, int max_components = 32) const;

  std::array<int, 4> roi_pixels(const common::ImageFrame & frame) const;

  int min_pixels() const;
  const common::color::ChromaticityColorModel & color_model() const;

  // 全图色度命中计数（**不含 ROI 裁剪**）：与 scan() 的 ROI 内命中对照，可区分
  // "整图都没有目标"（full=0 且 roi=0）与"目标被 ROI 裁掉"（full>0 且 roi=0）。
  // 纯函数、复用同一 color_.classify()，仅供调试；不在 components()/scan() 热路径上调用。
  RawHitCounts raw_hit_counts(const common::ImageFrame & frame) const;

  // 可回溯扫描：与 components() **同一套**色度判据与 4 连通域，但额外给出
  // 逐候选的实际像素掩膜、相机/采集 stamp、ROI、原始命中统计与拒绝项。
  // 仅供调试/诊断；不修改 components() 的正式语义。
  // camera_id 是候选的相机来源标记（head/wrist），stamp 与 frame_id 取自 ImageFrame。
  ColorScanResult scan(
    const common::ImageFrame & frame, int max_components = 32,
    const std::string & camera_id = "head") const;

private:
  void build_masks(
    const common::ImageFrame & frame, const std::array<int, 4> & window, std::uint8_t * labels) const;

  const common::color::ChromaticityColorModel & color_;
  std::array<double, 4> roi_;
  int min_pixels_;
  std::string backend_;
};

// ---------------------------------------------------------------------------
// 3D：ROI 点云清洗
// ---------------------------------------------------------------------------
struct RoiCloud {
  std::vector<common::Vec3> points;
  int input_count = 0;
  int removed_ground = 0;
  int removed_outliers = 0;
};

class RoiCloudProcessor
{
public:
  RoiCloudProcessor(
    double voxel_size, double ground_distance_threshold, const common::Vec3 & ground_normal_hint,
    double ground_max_angle_deg, double ground_min_inlier_ratio, int ground_max_iterations,
    int outlier_k, double outlier_stddev);

  RoiCloud process(const std::vector<common::Vec3> & points, bool remove_ground = true) const;

  double voxel_size() const;

private:
  std::pair<std::vector<common::Vec3>, int> remove_dominant_plane(
    const std::vector<common::Vec3> & points) const;

  std::pair<std::vector<common::Vec3>, int> remove_outliers(
    const std::vector<common::Vec3> & points) const;

  double voxel_size_;
  double ground_threshold_;
  common::Vec3 ground_normal_hint_;
  double ground_max_angle_deg_;
  double ground_min_inlier_ratio_;
  int ground_iterations_;
  int outlier_k_;
  double outlier_stddev_;
};

// ---------------------------------------------------------------------------
// 深度图反投影
// ---------------------------------------------------------------------------
struct DepthImage {
  int width = 0;
  int height = 0;
  std::vector<float> values;
  std::string frame_id = "head_camera_link";
};

// ---------------------------------------------------------------------------
// ROI/候选范围内的深度统计（T3）：有效比例、median/p10/p90、距离、样本数。
// 排除 0 / NaN / Inf / 负值 / 越界 / 超距；unit_scale 与 max_range 语义同 depth_to_points。
// ---------------------------------------------------------------------------
struct DepthStatistics {
  int sample_count = 0;      // 有效深度样本数（矩形 ROI 口径）
  int total_count = 0;       // ROI 内总像素
  // **矩形 ROI 口径**的有效比例：分母含膨胀 bbox 里的桌面/背景。
  // 要注意它不是"这块件有多少可用深度"——反投影实际只取 mask 内的点，
  // 两个口径混用会让人把"桌面深度很好"当成"件可测"。真正的件级指标见 mask_valid_ratio。
  double valid_ratio = 0.0;
  // ---- 口径区分（reviewer 要求：统计口径必须与取点口径一致）----
  int mask_pixel_count = 0;  // 颜色 mask 内像素数；0 表示调用方没给 mask
  double mask_valid_ratio = std::numeric_limits<double>::quiet_NaN();  // 无 mask 时为 NaN
  bool distribution_uses_mask = false;  // median/p10/p90/distance 是否按 mask 口径算
  double median_m = std::numeric_limits<double>::quiet_NaN();
  double p10_m = std::numeric_limits<double>::quiet_NaN();
  double p90_m = std::numeric_limits<double>::quiet_NaN();
  double distance_m = std::numeric_limits<double>::quiet_NaN();  // 距离估计（median）
  // OK / DEPTH_MISSING / DEPTH_INVALID / ROI_EMPTY
  std::string status = "DEPTH_MISSING";
};

// mask 非空时：另算一套 mask 口径（像素数/有效比例），并让 median/p10/p90/distance
// 按 mask 内样本统计 —— 那才是几何拟合真正会用到的那批点。
DepthStatistics depth_statistics(
  const DepthImage & depth, const std::array<int, 4> & bbox, double unit_scale = 1.0,
  double max_range_m = 4.0, double min_range_m = 0.05,
  const ColorComponentMask * mask = nullptr);

std::vector<common::Vec3> depth_to_points(
  const DepthImage & depth, const common::CameraIntrinsics & intrinsics,
  const std::optional<std::array<int, 4>> & bbox = std::nullopt, double unit_scale = 1.0,
  double max_range_m = 4.0, const ColorComponentMask * mask = nullptr);

std::vector<common::Vec3> points_in_projected_bbox(
  const std::vector<common::Vec3> & points, const std::array<int, 4> & bbox,
  const common::CameraIntrinsics & intrinsics, const std::string & frame_id,
  const std::string & camera_frame);
}  // namespace nvwa::perception

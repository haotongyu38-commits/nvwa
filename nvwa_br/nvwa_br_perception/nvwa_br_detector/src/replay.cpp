#include "nvwa_br_detector/replay.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <yaml-cpp/yaml.h>

#include "nvwa_facts/color.hpp"
#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/cuboid.hpp"
#include "nvwa_br_perception_core/geometry_evidence.hpp"
#include "nvwa_br_perception_core/geometry_segmentation.hpp"
#include "nvwa_br_perception_core/preprocess.hpp"
#include "nvwa_br_detector/debug_view.hpp"

namespace nvwa::detector
{
namespace
{
namespace core = nvwa::perception;
namespace common = nvwa::facts;

struct ReplayOptions {
  std::string rgb_path;
  std::string depth_path;
  std::string camera_info_path;
  std::string save_path;
  std::string json_path;
  std::string label = "SYNTHETIC";
  std::string kind = "350";  // 350 | 200（方块尺寸，几何重建用）
  std::string red_ref;       // 红参考面图（自标定）
  std::string blue_ref;      // 蓝参考面图（自标定）
  std::vector<double> roi{0.02, 0.05, 0.98, 0.95};
  int min_pixels = -1;  // -1 = 取 vision.yaml
  int max_components = 32;
  // CAMERA_ONLY 输出：实例掩膜 PNG 路径；空 = 不写。
  std::string instances_path;
  // 重力方向（相机光学系，指向**重力方向**的单位向量）。手持相机没有机器人 TF 时，
  // 由 Azure Kinect 的 IMU 加速度低通估计得到。没有它就**不许**判断"哪个面是顶面"——
  // camera_optical 系的 +Z 是光轴，不是"上"。
  std::optional<common::Vec3> gravity;
  std::string gravity_source = "NONE";  // NONE | IMU
  // 采集时刻（秒）。真实回放时由提帧工具从 bag 的 header.stamp 传入，离线审计可追溯。
  double capture_stamp_s = 0.0;
};

// 与 pipeline.cpp::VisionPipeline 构造里的 color_ 完全一致：单一色度判据来源。
common::color::ChromaticityColorModel color_model_from_config(const common::config::VisionConfig & config)
{
  common::color::ColorModelOptions options;
  options.pure_dominance = config.cameras.face.pure_dominance;
  options.mixed_low = config.cameras.face.mixed_low;
  options.mixed_high = config.cameras.face.mixed_high;
  options.min_coverage = config.cameras.face.min_coverage;
  options.min_samples = config.cameras.face.min_samples;
  options.min_sum = config.cameras.chromaticity.min_sum;
  options.red_r_min = config.cameras.chromaticity.red_r_min;
  options.red_r_minus_g_min = config.cameras.chromaticity.red_r_minus_g_min;
  options.red_r_minus_b_min = config.cameras.chromaticity.red_r_minus_b_min;
  options.blue_b_min = config.cameras.chromaticity.blue_b_min;
  options.blue_b_minus_r_min = config.cameras.chromaticity.blue_b_minus_r_min;
  options.blue_b_minus_g_min = config.cameras.chromaticity.blue_b_minus_g_min;
  common::color::ChromaticityColorModel model(options);
  std::vector<common::color::Rgb> red_ref;
  std::vector<common::color::Rgb> blue_ref;
  for (const auto & s : config.cameras.color_calibration.red_samples) {
    red_ref.push_back(common::color::Rgb{s[0], s[1], s[2]});
  }
  for (const auto & s : config.cameras.color_calibration.blue_samples) {
    blue_ref.push_back(common::color::Rgb{s[0], s[1], s[2]});
  }
  if (!red_ref.empty() && !blue_ref.empty()) {
    model.calibrate_from_faces(red_ref, blue_ref);
  }
  return model;
}

const char * team_label(common::TeamColor color)
{
  switch (color) {
    case common::TeamColor::RED:
      return "RED";
    case common::TeamColor::BLUE:
      return "BLUE";
    default:
      return "UNKNOWN";
  }
}

// ---------------------------------------------------------------------------
// 深度加载：16UC1（毫米）与 32FC1（米）两种编码，其余拒绝（不猜单位）。
// ---------------------------------------------------------------------------
std::optional<core::DepthImage> load_depth(const std::string & path, double & unit_scale)
{
  const cv::Mat image = cv::imread(path, cv::IMREAD_UNCHANGED);
  if (image.empty()) {
    return std::nullopt;
  }
  core::DepthImage depth;
  depth.width = image.cols;
  depth.height = image.rows;
  depth.frame_id = "camera_depth_optical_frame";
  depth.values.reserve(static_cast<std::size_t>(image.total()));
  if (image.type() == CV_16UC1) {
    unit_scale = 0.001;
    for (int y = 0; y < image.rows; ++y) {
      const std::uint16_t * row = image.ptr<std::uint16_t>(y);
      for (int x = 0; x < image.cols; ++x) {
        depth.values.push_back(static_cast<float>(row[x]));
      }
    }
    return depth;
  }
  if (image.type() == CV_32FC1) {
    unit_scale = 1.0;
    depth.values.assign(
      reinterpret_cast<const float *>(image.data),
      reinterpret_cast<const float *>(image.data) + image.total());
    return depth;
  }
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// 深度采样器：像素 -> 相机光学系点（离线无 TF，相机系即"base"）。复用生产 recover_edge_3d 语义。
// ---------------------------------------------------------------------------
core::DepthSampler make_replay_sampler(
  const core::DepthImage & depth, const common::CameraIntrinsics & intrinsics, double unit_scale)
{
  return [&depth, intrinsics, unit_scale](double u, double v) -> std::optional<common::Vec3> {
    const int ui = static_cast<int>(std::lround(u));
    const int vi = static_cast<int>(std::lround(v));
    if (ui < 0 || vi < 0 || ui >= depth.width || vi >= depth.height) {
      return std::nullopt;
    }
    const double z = static_cast<double>(depth.values[static_cast<std::size_t>(vi) * depth.width + ui]) *
                     unit_scale;
    if (!(z > 0.0) || !std::isfinite(z)) {
      return std::nullopt;
    }
    return common::Vec3{
      (u - intrinsics.cx) * z / intrinsics.fx, (v - intrinsics.cy) * z / intrinsics.fy, z};
  };
}

// ---------------------------------------------------------------------------
// 单候选几何重建（复用生产 cuboid 链：ROI 深度反投影 + 2D 棱线 + fit_cuboid）。
// ---------------------------------------------------------------------------
common::ObservedCuboid reconstruct_cuboid(
  const core::ColorCandidate & candidate, const cv::Mat & gray, const core::DepthImage & depth,
  const common::CameraIntrinsics & intrinsics, double unit_scale, common::PieceKind kind,
  const common::config::CuboidOperatorConfig & config)
{
  const std::array<int, 4> bbox = candidate.component.bbox;
  const std::vector<common::Vec3> points =
    core::depth_to_points(depth, intrinsics, bbox, unit_scale);
  const std::vector<core::Edge2D> edges = core::extract_edges_2d(gray, bbox, config);
  const core::DepthSampler sampler = make_replay_sampler(depth, intrinsics, unit_scale);
  common::ObservedCuboid cuboid =
    core::fit_cuboid(points, edges, sampler, kind, config, candidate.capture_stamp_s);
  return cuboid;
}

// ---------------------------------------------------------------------------
// 绘制几何：实测棱线（实线绿） vs 理论 OBB 边（虚线黄），状态（SINGLE_FACE_ONLY 等）落图。
// ---------------------------------------------------------------------------
void draw_cuboid_geometry(
  cv::Mat & canvas, const core::ProjectedCuboidEdges & projected, int candidate_id)
{
  // NOT_PROCESSED（预算外）不画任何几何，也不画"UNOBSERVABLE"冒充。
  if (projected.status == "NOT_PROCESSED") {
    return;
  }
  for (const core::ProjectedLine2D & line : projected.inferred) {
    if (!line.valid) {
      continue;
    }
    cv::line(canvas, cv::Point(static_cast<int>(line.u0), static_cast<int>(line.v0)),
             cv::Point(static_cast<int>(line.u1), static_cast<int>(line.v1)),
             cv::Scalar(0, 255, 255), 1, cv::LINE_AA);  // 黄虚线（理论）
  }
  for (const core::ProjectedLine2D & line : projected.measured) {
    if (!line.valid) {
      continue;
    }
    cv::line(canvas, cv::Point(static_cast<int>(line.u0), static_cast<int>(line.v0)),
             cv::Point(static_cast<int>(line.u1), static_cast<int>(line.v1)),
             cv::Scalar(0, 200, 0), 2, cv::LINE_AA);  // 绿实线（实测）
  }
  // 状态：#候选 MEASURED(绿) INFERRED(黄) 3D=状态。每个候选错开行，避免重叠。
  std::string legend = "#" + std::to_string(candidate_id) + " MEASURED(green) INFERRED(yellow) 3D=" +
                       projected.status;
  int baseline = 0;
  const cv::Size text = cv::getTextSize(legend, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
  const int y = 40 + candidate_id * 22;
  cv::rectangle(canvas, cv::Rect(8, y, text.width + 10, text.height + 6), cv::Scalar(18, 22, 30),
                cv::FILLED);
  cv::putText(canvas, legend, cv::Point(12, y + text.height + 1), cv::FONT_HERSHEY_SIMPLEX, 0.5,
              cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
}

// ---------------------------------------------------------------------------
// 候选叠加：复用 nvwa::detector::draw_color_candidates（真实 mask 半透明填充 +
// 白轮廓 + 黄角点 + 青 bbox + 标签），与本仓库 GUI 同一条绘制实现。
// ---------------------------------------------------------------------------
void draw_replay_overlay(
  cv::Mat & canvas, const core::ColorScanResult & scan, const std::string & label,
  const std::string & input_mode)
{
  // 左上角标来源（SYNTHETIC / REAL_REPLAY）+ 输入模式（RGB_ONLY / RGBD）。
  const std::string banner = label + " [" + input_mode + "]";
  cv::putText(canvas, banner, cv::Point(10, 22), cv::FONT_HERSHEY_SIMPLEX, 0.6,
              cv::Scalar(255, 255, 255), 2, cv::LINE_AA);

  // 候选叠加（mask 半透明填充 + 白轮廓 + 青 bbox + 黄角点）。文字标签/深度/几何
  // 详情在 JSON 里；此处只画像素证据，避免满屏红黑字。
  draw_color_candidates(canvas, scan, {}, CandidateOverlay::RAW_COLOR);
}

std::string json_escape(const std::string & text)
{
  std::string out;
  out.reserve(text.size());
  for (const char c : text)
  {
    switch (c) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\n':
        out += "\\n";
        break;
      default:
        out += c;
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// CAMERA_ONLY 几何：真实 bag 提帧 → 生产同源纯函数（无 TF、无重力）。
//
// 证据等级 REAL_REPLAY_GEOMETRY_ONLY：只测相机光学系的实例分割、平面法向、
// 面内实测跨度与 RANSAC 残差。没有合法重力轴，禁止称某面是水平顶面，
// 也禁止产出世界系位姿或可抓事实。gravity_known=false，tf_status=MISSING。
// ---------------------------------------------------------------------------
common::CameraIntrinsics parse_camera_info(const std::string & path, std::string & frame_id)
{
  common::CameraIntrinsics intrinsics;
  const YAML::Node node = YAML::LoadFile(path);
  intrinsics.fx = node["fx"].as<double>();
  intrinsics.fy = node["fy"].as<double>();
  intrinsics.cx = node["cx"].as<double>();
  intrinsics.cy = node["cy"].as<double>();
  intrinsics.width = node["width"].as<int>();
  intrinsics.height = node["height"].as<int>();
  if (node["frame_id"]) {
    frame_id = node["frame_id"].as<std::string>();
  }
  return intrinsics;
}

// JSON 数值：非有限（NaN/Inf）写 null，绝不写 NaN（非法 JSON）也不写 0 冒充实测。
// 几何量（米）用 6 位有效数字即可；采集时刻是 ~1.8e9 的大数，必须单独用定点格式，
// 否则 setprecision(6) 会把 1795242059.9518855 截成 1.79524e+09，丢掉微秒精度。
std::string json_number(double value)
{
  if (!std::isfinite(value)) {
    return "null";
  }
  std::ostringstream stream;
  stream << std::setprecision(6) << value;
  return stream.str();
}

std::string json_stamp(double value)
{
  if (!std::isfinite(value)) {
    return "null";
  }
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(6) << value;  // 微秒精度，足够 60ms 门
  return stream.str();
}

struct CameraOnlyInstance {
  int instance_id = -1;
  // 对象级分割状态与原因。不可用对象（BACKGROUND_CONNECTED / INSUFFICIENT_DEPTH /
  // DEPTH_DISCONTINUITY / ...）是**诊断证据**，必须保留，不能悄悄丢掉（任务书 4.3.4）。
  std::string state;
  std::string reason;
  bool usable = false;
  std::array<int, 4> bbox{{0, 0, 0, 0}};
  int point_count = 0;
  int color_hit_count = 0;
  double depth_median_m = std::numeric_limits<double>::quiet_NaN();
  core::SegmentationTrace trace;
  core::GeometryEvidence evidence;         // 仅 usable=true 时有效
  std::vector<core::PixelPoint3D> pixels;  // 仅 usable=true 时非空
};

struct CameraOnlyCandidate {
  int candidate_id = -1;
  std::string color;
  std::array<int, 4> bbox{{0, 0, 0, 0}};
  int pixel_count = 0;
  // ROI 口径（整块 bbox）与 mask 口径（颜色命中像素）分开，见 E-28。
  double roi_depth_p50_m = std::numeric_limits<double>::quiet_NaN();
  double mask_depth_p50_m = std::numeric_limits<double>::quiet_NaN();
  double mask_valid_ratio = std::numeric_limits<double>::quiet_NaN();
  std::string segment_status;
  int segment_instances = 0;      // usable_objects() 数量
  int segment_objects_total = 0;  // 全部对象（含被拒的诊断对象）
  core::SegmentationTrace trace;
  std::vector<CameraOnlyInstance> instances;
};

// 主导平面（内点最多的那个）。无平面时返回 nullptr，调用方不得填 0 冒充。
const core::PlaneEvidence * dominant_plane(const core::GeometryEvidence & evidence)
{
  const core::PlaneEvidence * best = nullptr;
  for (const core::PlaneEvidence & plane : evidence.planes) {
    if (best == nullptr || plane.inlier_count > best->inlier_count) {
      best = &plane;
    }
  }
  return best;
}

std::string camera_only_json(
  const ReplayOptions & options, const core::ColorScanResult & scan, const std::string & rgb_path,
  const common::CameraIntrinsics & intrinsics, double unit_scale, const std::string & frame_id,
  const std::vector<CameraOnlyCandidate> & candidates)
{
  std::ostringstream out;
  out << "{\n";
  out << "  \"source\": \"" << json_escape(rgb_path) << "\",\n";
  out << "  \"label\": \"" << json_escape(options.label) << "\",\n";
  out << "  \"mode\": \"camera-only\",\n";
  out << "  \"gravity_known\": " << (options.gravity.has_value() ? "true" : "false") << ",\n";
  out << "  \"gravity_source\": \"" << json_escape(options.gravity_source) << "\",\n";
  if (options.gravity.has_value()) {
    out << "  \"gravity_camera_frame\": [" << options.gravity->x << ", " << options.gravity->y
        << ", " << options.gravity->z << "],\n";
  }
  out << "  \"tf_status\": \"MISSING\",\n";
  out << "  \"capture_stamp_s\": " << json_stamp(options.capture_stamp_s) << ",\n";
  out << "  \"camera_info\": {\"fx\": " << intrinsics.fx << ", \"fy\": " << intrinsics.fy
      << ", \"cx\": " << intrinsics.cx << ", \"cy\": " << intrinsics.cy
      << ", \"width\": " << intrinsics.width << ", \"height\": " << intrinsics.height
      << ", \"frame_id\": \"" << json_escape(frame_id) << "\"},\n";
  out << "  \"depth_unit_scale\": " << unit_scale << ",\n";
  out << "  \"status\": \"" << json_escape(scan.status) << "\",\n";
  out << "  \"candidates\": [\n";
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    const CameraOnlyCandidate & cand = candidates[i];
    out << "    {\"candidate_id\": " << cand.candidate_id
        << ", \"color\": \"" << json_escape(cand.color)
        << "\", \"pixel_count\": " << cand.pixel_count
        << ", \"bbox\": [" << cand.bbox[0] << ", " << cand.bbox[1] << ", " << cand.bbox[2] << ", "
        << cand.bbox[3] << "]"
        << ", \"roi_depth_p50_m\": " << json_number(cand.roi_depth_p50_m)
        << ", \"mask_depth_p50_m\": " << json_number(cand.mask_depth_p50_m)
        << ", \"mask_valid_ratio\": " << json_number(cand.mask_valid_ratio)
        << ", \"segment_status\": \"" << json_escape(cand.segment_status)
        << "\", \"segment_instances\": " << cand.segment_instances
        << ", \"segment_objects_total\": " << cand.segment_objects_total
        << ", \"segmentation_trace\": {"
        << "\"input_bbox\": [" << cand.trace.input_bbox[0] << ", " << cand.trace.input_bbox[1]
        << ", " << cand.trace.input_bbox[2] << ", " << cand.trace.input_bbox[3] << "]"
        << ", \"effective_bbox\": [" << cand.trace.effective_bbox[0] << ", "
        << cand.trace.effective_bbox[1] << ", " << cand.trace.effective_bbox[2] << ", "
        << cand.trace.effective_bbox[3] << "]"
        << ", \"roi_pixels\": " << cand.trace.roi_pixels
        << ", \"valid_depth_pixels\": " << cand.trace.valid_depth_pixels
        << ", \"color_mask_pixels\": " << cand.trace.color_mask_pixels
        << ", \"seed_pixels\": " << cand.trace.seed_pixels
        << ", \"grown_pixels\": " << cand.trace.grown_pixels
        << ", \"stored_points\": " << cand.trace.stored_points
        << ", \"outside_color_pixels\": " << cand.trace.outside_color_pixels
        << ", \"growth_ratio\": " << json_number(cand.trace.growth_ratio)
        << ", \"outside_color_ratio\": " << json_number(cand.trace.outside_color_ratio)
        << ", \"instance_inside_roi\": "
        << (cand.trace.instance_inside_roi ? "true" : "false") << "},\n";
    out << "      \"instances\": [\n";
    for (std::size_t k = 0; k < cand.instances.size(); ++k) {
      const CameraOnlyInstance & inst = cand.instances[k];
      out << "        {\"instance_id\": " << inst.instance_id
          << ", \"state\": \"" << json_escape(inst.state)
          << "\", \"reason\": \"" << json_escape(inst.reason)
          << "\", \"usable\": " << (inst.usable ? "true" : "false")
          << ", \"point_count\": " << inst.point_count
          << ", \"color_hit_count\": " << inst.color_hit_count
          << ", \"depth_median_m\": " << json_number(inst.depth_median_m)
          << ", \"pixel_bbox\": [" << inst.bbox[0] << ", " << inst.bbox[1] << ", " << inst.bbox[2]
          << ", " << inst.bbox[3] << "]"
          << ", \"trace\": {\"seed_pixels\": " << inst.trace.seed_pixels
          << ", \"grown_pixels\": " << inst.trace.grown_pixels
          << ", \"stored_points\": " << inst.trace.stored_points
          << ", \"outside_color_pixels\": " << inst.trace.outside_color_pixels
          << ", \"growth_ratio\": " << json_number(inst.trace.growth_ratio)
          << ", \"outside_color_ratio\": " << json_number(inst.trace.outside_color_ratio)
          << ", \"depth_min_m\": " << json_number(inst.trace.depth_min_m)
          << ", \"depth_max_m\": " << json_number(inst.trace.depth_max_m)
          << ", \"depth_span_m\": " << json_number(inst.trace.depth_span_m)
          << ", \"extent_m\": " << json_number(inst.trace.extent_m)
          << ", \"inside_roi\": " << (inst.trace.instance_inside_roi ? "true" : "false")
          << "}";
      if (inst.usable) {
        const core::PlaneEvidence * dominant = dominant_plane(inst.evidence);
        out << ", \"evidence_status\": \"" << json_escape(inst.evidence.status)
            << "\", \"face_count\": " << static_cast<int>(inst.evidence.face_count)
            << ", \"orthogonal_pairs\": " << inst.evidence.orthogonal_pairs
            << ", \"plane_inliers\": "
            << (dominant ? static_cast<long long>(dominant->inlier_count) : 0)
            << ", \"plane_rms_m\": "
            << json_number(dominant ? dominant->rms_error_m
                                    : std::numeric_limits<double>::quiet_NaN())
            << ", \"measured_long_m\": " << json_number(inst.evidence.measured_long_m)
            << ", \"measured_short_m\": " << json_number(inst.evidence.measured_short_m)
            << ", \"size_evidence\": \"" << core::to_string(inst.evidence.size_evidence) << "\""
            << ", \"matches_long_350\": " << (inst.evidence.matches_long_350 ? "true" : "false")
            << ", \"matches_short_200\": " << (inst.evidence.matches_short_200 ? "true" : "false")
            << ",\n";
        out << "          \"planes\": [\n";
        for (std::size_t p = 0; p < inst.evidence.planes.size(); ++p) {
          const core::PlaneEvidence & plane = inst.evidence.planes[p];
          out << "            {\"normal\": [" << plane.normal.x << ", " << plane.normal.y << ", "
              << plane.normal.z << "], \"centroid\": [" << plane.centroid.x << ", "
              << plane.centroid.y << ", " << plane.centroid.z
              << "], \"inliers\": " << plane.inlier_count
              << ", \"inlier_ratio\": " << plane.inlier_ratio
              << ", \"rms_m\": " << json_number(plane.rms_error_m)
              << ", \"extent_a_m\": " << json_number(plane.extent_a_m)
              << ", \"extent_b_m\": " << json_number(plane.extent_b_m) << "}";
          out << (p + 1U < inst.evidence.planes.size() ? ",\n" : "\n");
        }
        out << "          ]";
      }
      out << "}";
      out << (k + 1U < cand.instances.size() ? ",\n" : "\n");
    }
    out << "      ]\n";
    out << "    }";
    out << (i + 1U < candidates.size() ? ",\n" : "\n");
  }
  out << "  ]\n";
  out << "}\n";
  return out.str();
}

// 实例掩膜可视化：黑底 + 每个实例用不同颜色涂像素 + 白框 + 图例。
void draw_instance_mask(
  cv::Mat & canvas, int width, int height, const std::vector<CameraOnlyCandidate> & candidates)
{
  canvas = cv::Mat::zeros(height, width, CV_8UC3);
  const std::array<cv::Scalar, 6> palette{{
    cv::Scalar(0, 0, 255),    // 红（BGR）
    cv::Scalar(0, 255, 0),    // 绿
    cv::Scalar(255, 0, 0),    // 蓝
    cv::Scalar(0, 255, 255),  // 黄
    cv::Scalar(255, 0, 255),  // 品红
    cv::Scalar(255, 255, 0),  // 青
  }};
  for (const CameraOnlyCandidate & cand : candidates) {
    for (const CameraOnlyInstance & inst : cand.instances) {
      const cv::Scalar color = palette[static_cast<std::size_t>(inst.instance_id) % palette.size()];
      for (const core::PixelPoint3D & pixel : inst.pixels) {
        if (pixel.u < 0 || pixel.v < 0 || pixel.u >= width || pixel.v >= height) {
          continue;
        }
        canvas.at<cv::Vec3b>(pixel.v, pixel.u) = cv::Vec3b(
          static_cast<uchar>(color[0]), static_cast<uchar>(color[1]), static_cast<uchar>(color[2]));
      }
      cv::rectangle(
        canvas, cv::Point(inst.bbox[0], inst.bbox[1]), cv::Point(inst.bbox[2], inst.bbox[3]),
        cv::Scalar(255, 255, 255), 1);
    }
  }
  const std::string legend = "CAMERA_ONLY instances (per-instance color, white=bbox)";
  cv::putText(
    canvas, legend, cv::Point(10, 22), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(200, 200, 200), 1,
    cv::LINE_AA);
}

std::string scan_to_json(
  const ReplayOptions & options, const core::ColorScanResult & scan,
  const core::RawHitCounts & raw, const std::string & rgb_path,
  const std::vector<core::DepthStatistics> & depth_stats, const std::string & input_mode,
  const std::vector<core::ProjectedCuboidEdges> & geoms)
{
  std::ostringstream out;
  out << "{\n";
  out << "  \"source\": \"" << json_escape(rgb_path) << "\",\n";
  out << "  \"label\": \"" << json_escape(options.label) << "\",\n";
  out << "  \"input_mode\": \"" << input_mode << "\",\n";
  out << "  \"status\": \"" << scan.status << "\",\n";
  out << "  \"backend\": \"" << scan.backend << "\",\n";
  out << "  \"min_pixels\": " << options.min_pixels << ",\n";
  out << "  \"raw_hit_counts\": {\"red\": " << raw.red << ", \"blue\": " << raw.blue
      << ", \"total_pixels\": " << raw.total_pixels << "},\n";
  out << "  \"roi_stats\": {"
      << "\"total_pixels\": " << scan.stats.roi_total_pixels
      << ", \"red_hit\": " << scan.stats.red_hit_pixels
      << ", \"blue_hit\": " << scan.stats.blue_hit_pixels
      << ", \"red_components\": " << scan.stats.red_components_total
      << ", \"blue_components\": " << scan.stats.blue_components_total
      << ", \"rejected_too_small\": " << scan.stats.rejected_too_small << "},\n";
  out << "  \"candidates\": [\n";
  for (std::size_t i = 0; i < scan.candidates.size(); ++i)
  {
    const core::ColorCandidate & c = scan.candidates[i];
    out << "    {\"id\": " << c.candidate_id
        << ", \"camera\": \"" << json_escape(c.camera_id)
        << "\", \"color\": \"" << team_label(c.component.color)
        << "\", \"pixel_count\": " << c.component.pixel_count
        << ", \"bbox\": [" << c.component.bbox[0] << ", " << c.component.bbox[1] << ", "
        << c.component.bbox[2] << ", " << c.component.bbox[3] << "]"
        << ", \"centroid_px\": [" << c.component.centroid_px[0] << ", "
        << c.component.centroid_px[1] << "]"
        << ", \"fill_ratio\": " << c.component.fill_ratio
        << ", \"mask_count\": " << c.mask.count();
    if (i < depth_stats.size()) {
      const core::DepthStatistics & stat = depth_stats[i];
      out << ", \"depth\": {\"status\": \"" << json_escape(stat.status) << "\"";
      if (stat.status == "OK") {
        out << ", \"distance_m\": " << stat.distance_m
            << ", \"valid_ratio\": " << stat.valid_ratio
            << ", \"median_m\": " << stat.median_m
            << ", \"p10_m\": " << stat.p10_m
            << ", \"p90_m\": " << stat.p90_m
            << ", \"sample_count\": " << stat.sample_count;
      }
      out << "}";
    }
    if (i < geoms.size()) {
      out << ", \"geometry\": {\"status\": \"" << json_escape(geoms[i].status)
          << "\", \"measured_edges\": " << geoms[i].measured.size()
          << ", \"inferred_edges\": " << geoms[i].inferred.size() << "}";
    } else if (!geoms.empty()) {
      out << ", \"geometry\": {\"status\": \"NOT_PROCESSED\"}";
    }
    out << "}";
    out << (i + 1U < scan.candidates.size() ? ",\n" : "\n");
  }
  out << "  ],\n";
  out << "  \"rejected\": [\n";
  for (std::size_t i = 0; i < scan.rejected.size(); ++i)
  {
    const core::ColorCandidate & c = scan.rejected[i];
    out << "    {\"id\": " << c.candidate_id
        << ", \"color\": \"" << team_label(c.component.color)
        << "\", \"pixel_count\": " << c.component.pixel_count
        << ", \"bbox\": [" << c.component.bbox[0] << ", " << c.component.bbox[1] << ", "
        << c.component.bbox[2] << ", " << c.component.bbox[3] << "]"
        << ", \"reason\": \"COLOR_COMPONENT_TOO_SMALL\"}";
    out << (i + 1U < scan.rejected.size() ? ",\n" : "\n");
  }
  out << "  ]\n";
  out << "}\n";
  return out.str();
}

void print_usage()
{
  std::printf(
    "用法：meic_vision_replay [选项]\n"
    "  --rgb <路径>           输入 RGB 图像（必需）\n"
    "  --save <路径>          叠加后的图像输出（png）\n"
    "  --json <路径>          候选/拒绝/统计的 JSON 输出\n"
    "  --depth <路径>         可选深度图（16UC1 毫米 / 32FC1 米），用于距离/几何\n"
    "  --camera-info <路径>   真实内参 JSON（fx/fy/cx/cy/width/height/frame_id）。\n"
    "                         提供后进入 CAMERA_ONLY 几何：实例分割+几何证据，\n"
    "                         不退回 vision.yaml 旧内参，不产出世界系位姿。\n"
    "  --instances <路径>     实例掩膜 PNG（CAMERA_ONLY 模式，黑底逐实例涂色）\n"
    "  --stamp <秒>           采集时刻（真实回放从 bag header.stamp 传入，写入 JSON）\n"
    "  --kind <350|200>       方块尺寸，几何重建用（默认 350）\n"
    "  --red-ref <路径>       红参考面图，自标定色度（应对光照/白平衡）\n"
    "  --blue-ref <路径>      蓝参考面图，自标定色度\n"
    "  --label <标签>         来源标记，默认 SYNTHETIC；真实回放传 REAL_REPLAY\n"
    "  --min-pixels <N>       最小连通域像素（默认取 vision.yaml，此处可覆盖）\n"
    "  --roi x0,y0,x1,y1      归一化 ROI（默认取 vision.yaml）\n"
    "  --max-components <N>   候选数上限（默认 32）\n"
    "  -h, --help             显示本帮助\n");
}

bool write_text(const std::string & path, const std::string & content, std::string & error)
{
  std::ofstream stream(path, std::ios::out | std::ios::binary);
  if (!stream.is_open())
  {
    error = "无法打开文件写入：" + path;
    return false;
  }
  stream << content;
  return true;
}
}  // namespace

int run_replay(int argc, char ** argv)
{
  ReplayOptions options;
  bool has_roi_override = false;
  for (int index = 1; index < argc; ++index)
  {
    const std::string argument(argv[index]);
    auto take_value = [&](std::string & target) {
      if (index + 1 < argc) {
        target = argv[++index];
        return true;
      }
      std::fprintf(stderr, "%s 需要一个值\n", argument.c_str());
      return false;
    };
    if (argument == "-h" || argument == "--help") {
      print_usage();
      return 0;
    } else if (argument == "--rgb") {
      if (!take_value(options.rgb_path)) return 2;
    } else if (argument == "--save") {
      if (!take_value(options.save_path)) return 2;
    } else if (argument == "--json") {
      if (!take_value(options.json_path)) return 2;
    } else if (argument == "--depth") {
      if (!take_value(options.depth_path)) return 2;
    } else if (argument == "--camera-info") {
      if (!take_value(options.camera_info_path)) return 2;
    } else if (argument == "--gravity") {
      if (++index >= argc) {
        std::fprintf(stderr, "--gravity 需要 \"x,y,z\"\n");
        return 1;
      }
      double gx = 0.0, gy = 0.0, gz = 0.0;
      if (std::sscanf(argv[index], "%lf,%lf,%lf", &gx, &gy, &gz) != 3) {
        std::fprintf(stderr, "--gravity 需要 \"x,y,z\"\n");
        return 1;
      }
      const double norm = std::sqrt(gx * gx + gy * gy + gz * gz);
      if (!(norm > 1e-6)) {
        std::fprintf(stderr, "--gravity 不能是零向量\n");
        return 1;
      }
      options.gravity = common::Vec3{gx / norm, gy / norm, gz / norm};
      options.gravity_source = "IMU";
    } else if (argument == "--instances") {
      if (!take_value(options.instances_path)) return 2;
    } else if (argument == "--stamp") {
      std::string text;
      if (!take_value(text)) return 2;
      try {
        options.capture_stamp_s = std::stod(text);
      } catch (const std::exception &) {
        std::fprintf(stderr, "--stamp 需要数字\n");
        return 2;
      }
    } else if (argument == "--label") {
      if (!take_value(options.label)) return 2;
    } else if (argument == "--kind") {
      if (!take_value(options.kind)) return 2;
    } else if (argument == "--red-ref") {
      if (!take_value(options.red_ref)) return 2;
    } else if (argument == "--blue-ref") {
      if (!take_value(options.blue_ref)) return 2;
    } else if (argument == "--min-pixels") {
      std::string text;
      if (!take_value(text)) return 2;
      try {
        options.min_pixels = std::stoi(text);
      } catch (const std::exception &) {
        std::fprintf(stderr, "--min-pixels 需要整数\n");
        return 2;
      }
    } else if (argument == "--roi") {
      std::string text;
      if (!take_value(text)) return 2;
      options.roi.clear();
      std::stringstream stream(text);
      std::string part;
      while (std::getline(stream, part, ',')) {
        try {
          options.roi.push_back(std::stod(part));
        } catch (const std::exception &) {
          std::fprintf(stderr, "--roi 需要 4 个逗号分隔数字\n");
          return 2;
        }
      }
      has_roi_override = true;
    } else if (argument == "--max-components") {
      std::string text;
      if (!take_value(text)) return 2;
      try {
        options.max_components = std::stoi(text);
      } catch (const std::exception &) {
        std::fprintf(stderr, "--max-components 需要整数\n");
        return 2;
      }
    } else {
      std::fprintf(stderr, "未知参数：%s（--help 查看用法）\n", argument.c_str());
      return 2;
    }
  }

  if (options.rgb_path.empty()) {
    std::fprintf(stderr, "必须提供 --rgb <路径>（--help 查看用法）\n");
    return 2;
  }

  // 复用生产的色度判据与 ROI/min_pixels：从 vision.yaml 加载配置（同 pipeline）。
  common::config::VisionConfig config;
  try {
    config = common::config::VisionConfig::from_yaml(std::nullopt, common::TeamColor::RED);
  } catch (const std::exception & error) {
    std::fprintf(
      stderr, "加载 vision.yaml 失败：%s\n修法：先 colcon build，或设 MEIC_VISION_CONFIG 指向 "
              "src/action/bringup/nvwa_br_bringup/config/vision.yaml\n", error.what());
    return 1;
  }
  common::color::ChromaticityColorModel color = color_model_from_config(config);
  // --red-ref/--blue-ref：从参考面图采样像素自标定（应对光照/白平衡），覆盖冷启动门限。
  if (!options.red_ref.empty() && !options.blue_ref.empty()) {
    const auto sample = [](const std::string & path) {
      std::vector<common::color::Rgb> pixels;
      cv::Mat bgr = cv::imread(path, cv::IMREAD_COLOR);
      if (bgr.empty()) {
        return pixels;
      }
      cv::Mat rgb;
      cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
      pixels.reserve(static_cast<std::size_t>(rgb.total()));
      for (int y = 0; y < rgb.rows; ++y) {
        const std::uint8_t * row = rgb.ptr<std::uint8_t>(y);
        for (int x = 0; x < rgb.cols; ++x) {
          pixels.push_back(common::color::Rgb{row[x * 3], row[x * 3 + 1], row[x * 3 + 2]});
        }
      }
      return pixels;
    };
    const auto red = sample(options.red_ref);
    const auto blue = sample(options.blue_ref);
    if (red.size() >= 20U && blue.size() >= 20U) {
      color.calibrate_from_faces(red, blue);
      std::printf("[calib] 红=%zu 蓝=%zu 样本已校准参考色度（距离分类，对光照鲁棒）\n",
                  red.size(), blue.size());
    } else {
      std::printf("[calib] 样本不足(<20)：红=%zu 蓝=%zu，保持冷启动门限\n", red.size(), blue.size());
    }
  }
  if (!has_roi_override) {
    options.roi.assign(config.cameras.roi_normalized.begin(), config.cameras.roi_normalized.end());
  }
  if (options.min_pixels < 0) {
    // 未显式覆盖时取配置值，保证"判据只有 vision.yaml 一处来源"。
    options.min_pixels = config.cameras.min_component_pixels;
  }
  core::ImagePreprocessor preprocessor(color, options.roi, options.min_pixels, true);

  // 读 RGB（OpenCV 默认 BGR -> 转 RGB，与 ImageFrame 的 RGB 序一致）。
  cv::Mat bgr = cv::imread(options.rgb_path, cv::IMREAD_COLOR);
  if (bgr.empty()) {
    std::fprintf(stderr, "无法读取 RGB 图像：%s\n", options.rgb_path.c_str());
    return 1;
  }
  cv::Mat rgb_image;
  cv::cvtColor(bgr, rgb_image, cv::COLOR_BGR2RGB);

  common::ImageFrame frame;
  frame.width = rgb_image.cols;
  frame.height = rgb_image.rows;
  frame.rgb.assign(rgb_image.data, rgb_image.data + static_cast<std::size_t>(rgb_image.cols) * rgb_image.rows * 3U);
  frame.stamp_s = 0.0;
  frame.frame_id = "camera_color_optical_frame";

  // 完整候选：深度统计 + 几何重建用**全量候选**（显示过滤不删送去几何的候选）。
  const core::ColorScanResult full_scan = preprocessor.scan(frame, options.max_components);
  const core::RawHitCounts raw = preprocessor.raw_hit_counts(frame);

  // 显示过滤只作用于**显示副本**，不影响几何分析的候选列表。
  core::ColorScanResult display_scan = full_scan;
  filter_display_candidates(display_scan);

  const std::string input_mode = options.depth_path.empty() ? "RGB_ONLY" : "RGBD";

  // CAMERA_ONLY：提供真实内参 + 深度时，走生产同源实例分割/几何证据（无 TF、无重力）。
  const bool camera_only = !options.depth_path.empty() && !options.camera_info_path.empty();

  // 可选深度：对**全量候选**算深度统计 + 几何重建（前 3 个，记录未处理）。
  std::vector<core::DepthStatistics> depth_stats;
  std::vector<core::ProjectedCuboidEdges> geoms;
  std::vector<CameraOnlyCandidate> camera_only_candidates;
  std::optional<core::DepthImage> depth_opt;
  double depth_unit_scale = 1.0;
  std::string camera_frame_id = "camera_color_optical_frame";
  common::CameraIntrinsics intrinsics = config.cameras.head.intrinsics;
  if (camera_only) {
    // 真实内参，绝不退回 vision.yaml 的旧分辨率内参（E-11/任务书 4.3.1）。
    intrinsics = parse_camera_info(options.camera_info_path, camera_frame_id);
    if (!(intrinsics.fx > 0.0) || !(intrinsics.fy > 0.0)) {
      std::fprintf(stderr, "camera-info 内参无效（fx/fy 必须 > 0）：%s\n",
                   options.camera_info_path.c_str());
      return 1;
    }
  }
  if (!options.depth_path.empty()) {
    depth_opt = load_depth(options.depth_path, depth_unit_scale);
    if (!depth_opt.has_value()) {
      std::fprintf(stderr, "深度图格式不支持或无法读取（需 16UC1 毫米 / 32FC1 米）：%s\n",
                   options.depth_path.c_str());
      return 1;
    }
    if (camera_only) {
      // 生产同源：每个颜色候选 -> 局部 RGB-D 实例分割 -> 逐实例几何证据。
      camera_only_candidates.reserve(full_scan.candidates.size());
      for (const core::ColorCandidate & candidate : full_scan.candidates) {
        CameraOnlyCandidate cand;
        cand.candidate_id = candidate.candidate_id;
        cand.color = team_label(candidate.component.color);
        cand.bbox = candidate.component.bbox;
        cand.pixel_count = candidate.component.pixel_count;
        // ROI 口径与 mask 口径分开（E-28），两套中位数分别落 JSON。
        const core::DepthStatistics roi_stat =
          core::depth_statistics(*depth_opt, candidate.component.bbox, depth_unit_scale);
        cand.roi_depth_p50_m = roi_stat.median_m;
        const core::DepthStatistics mask_stat = core::depth_statistics(
          *depth_opt, candidate.component.bbox, depth_unit_scale, 4.0, 0.05, &candidate.mask);
        cand.mask_depth_p50_m = mask_stat.median_m;
        cand.mask_valid_ratio = mask_stat.mask_valid_ratio;

        core::SegmentationInput seg_in;
        seg_in.depth = &(*depth_opt);
        seg_in.intrinsics = intrinsics;
        seg_in.bbox = candidate.component.bbox;
        seg_in.mask = &candidate.mask;
        seg_in.unit_scale = depth_unit_scale;  // 16UC1 = 毫米，转米
        const core::SegmentationResult segmentation = core::segment_rgbd_instances(seg_in);
        cand.segment_status = segmentation.status;
        cand.segment_instances = segmentation.usable_objects();
        cand.segment_objects_total = static_cast<int>(segmentation.objects.size());
        cand.trace = segmentation.trace;

        int instance_id = 0;
        for (const core::SegmentedObject & object : segmentation.objects) {
          CameraOnlyInstance inst;
          inst.instance_id = instance_id++;
          inst.state = core::to_string(object.state);
          inst.reason = object.reason;
          inst.usable = object.usable();
          inst.bbox = object.pixel_bbox;
          inst.point_count = static_cast<int>(object.point_count());
          inst.color_hit_count = object.color_hit_count;
          inst.depth_median_m = object.depth_median_m;
          inst.trace = object.trace;
          if (object.usable()) {
            // 只有可用实例才有几何证据；被拒对象只保留 state/reason 诊断。
            inst.evidence = core::analyze_geometry_evidence(object.points);
            inst.pixels = object.points;
          }
          cand.instances.push_back(std::move(inst));
        }
        // 大件优先：与生产 roi_points_camera_frame 的稳定排序一致；被拒对象按点数排在后。
        std::stable_sort(
          cand.instances.begin(), cand.instances.end(),
          [](const CameraOnlyInstance & a, const CameraOnlyInstance & b) {
            if (a.usable != b.usable) {
              return a.usable;
            }
            return a.point_count > b.point_count;
          });
        camera_only_candidates.push_back(std::move(cand));
      }
    } else {
      cv::Mat gray;
      cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
      const common::PieceKind kind =
        options.kind == "200" ? common::PieceKind::TOP_200 : common::PieceKind::HEAVY_350;
      constexpr std::size_t kGeomBudget = 3;
      depth_stats.reserve(full_scan.candidates.size());
      geoms.reserve(full_scan.candidates.size());
      for (std::size_t i = 0; i < full_scan.candidates.size(); ++i) {
        depth_stats.push_back(core::depth_statistics(
          *depth_opt, full_scan.candidates[i].component.bbox, depth_unit_scale));
        if (i < kGeomBudget) {
          const common::ObservedCuboid cuboid = reconstruct_cuboid(
            full_scan.candidates[i], gray, *depth_opt, intrinsics, depth_unit_scale, kind,
            config.operators.cuboid);
          geoms.push_back(core::project_cuboid_edges(cuboid, intrinsics));
        } else {
          // 预算外，未做几何：**不得**用 ProjectedCuboidEdges 默认值(UNOBSERVABLE)冒充。
          core::ProjectedCuboidEdges skipped;
          skipped.status = "NOT_PROCESSED";
          geoms.push_back(skipped);
        }
      }
    }
  }

  // 叠加到原 RGB：显示副本 + 输入模式；几何投影画最大候选（若已处理）。
  cv::Mat canvas;
  cv::cvtColor(rgb_image, canvas, cv::COLOR_RGB2BGR);
  draw_replay_overlay(canvas, display_scan, options.label, input_mode);
  // 每个已处理候选的几何都落图（含第 2、3 个）；NOT_PROCESSED 候选不画几何。
  for (std::size_t i = 0; i < geoms.size(); ++i) {
    draw_cuboid_geometry(canvas, geoms[i], static_cast<int>(i));
  }

  int exit_code = 0;
  if (!options.save_path.empty()) {
    if (!cv::imwrite(options.save_path, canvas)) {
      std::fprintf(stderr, "保存图像失败：%s\n", options.save_path.c_str());
      exit_code = 1;
    } else {
      std::printf("已保存叠加图：%s\n", options.save_path.c_str());
    }
  }
  // 实例掩膜：CAMERA_ONLY 单独落一张黑底逐实例涂色图，不与颜色叠加图混用。
  if (camera_only && !options.instances_path.empty()) {
    cv::Mat mask_canvas;
    draw_instance_mask(mask_canvas, rgb_image.cols, rgb_image.rows, camera_only_candidates);
    if (!cv::imwrite(options.instances_path, mask_canvas)) {
      std::fprintf(stderr, "保存实例掩膜失败：%s\n", options.instances_path.c_str());
      exit_code = 1;
    } else {
      std::printf("已保存实例掩膜：%s\n", options.instances_path.c_str());
    }
  }
  if (!options.json_path.empty()) {
    std::string error;
    const std::string json =
      camera_only
        ? camera_only_json(
            options, full_scan, options.rgb_path, intrinsics, depth_unit_scale, camera_frame_id,
            camera_only_candidates)
        : scan_to_json(options, full_scan, raw, options.rgb_path, depth_stats, input_mode, geoms);
    if (!write_text(options.json_path, json, error)) {
      std::fprintf(stderr, "保存 JSON 失败：%s\n", error.c_str());
      exit_code = 1;
    } else {
      std::printf("已保存 JSON：%s\n", options.json_path.c_str());
    }
  }
  if (options.save_path.empty() && options.json_path.empty()) {
    std::fputs(
      camera_only
        ? camera_only_json(
            options, full_scan, options.rgb_path, intrinsics, depth_unit_scale, camera_frame_id,
            camera_only_candidates)
              .c_str()
        : scan_to_json(options, full_scan, raw, options.rgb_path, depth_stats, input_mode, geoms)
              .c_str(),
      stdout);
  }
  return exit_code;
}
}  // namespace nvwa::detector

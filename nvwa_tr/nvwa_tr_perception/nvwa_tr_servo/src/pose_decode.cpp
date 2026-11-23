#include "nvwa_tr_servo/pose_decode.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "nvwa_tr_servo/yolo_postproc.hpp"

namespace nvwa::servo
{
namespace
{
inline float attribute(
  const float * data, int cols, int candidate, int index, bool attrs_in_columns)
{
  return attrs_in_columns ? data[static_cast<std::size_t>(candidate) * cols + index]
                          : data[static_cast<std::size_t>(index) * cols + candidate];
}

inline bool inside_content(double px, double py, const Letterbox & box)
{
  const double x0 = box.pad_x;
  const double y0 = box.pad_y;
  const double x1 = box.pad_x + static_cast<double>(box.resized_w());
  const double y1 = box.pad_y + static_cast<double>(box.resized_h());
  // 允许半像素的边界容差：整数量化会让边界点正好落在 x1 上。
  return px >= x0 - 0.5 && px <= x1 + 0.5 && py >= y0 - 0.5 && py <= y1 + 0.5;
}
}  // namespace

int pose_attribute_count(const PoseDecodeConfig & config)
{
  const int extra = config.has_objectness ? 1 : 0;
  return 4 + extra + std::max(0, config.num_classes) +
         3 * std::max(0, config.keypoint_count);
}

std::vector<PoseDetection> decode_yolo_pose(
  const float * data, int rows, int cols, const PoseDecodeConfig & config,
  const Letterbox & letterbox, PoseDecodeStats * stats)
{
  PoseDecodeStats local;
  PoseDecodeStats & out = stats != nullptr ? *stats : local;
  out = PoseDecodeStats{};

  std::vector<PoseDetection> result;
  if (data == nullptr || rows <= 0 || cols <= 0) {
    out.attribute_mismatch = 1;
    return result;
  }

  const int attrs = pose_attribute_count(config);
  const int keypoints = std::max(0, config.keypoint_count);
  const int classes = std::max(0, config.num_classes);

  // 布局判定：属性维是"短的那一维"。两者都等于 attrs 时无法区分，直接拒绝 ——
  // 猜错的代价是所有点坐标系统性错位，而这个错误在画面上看不出来。
  bool attrs_in_columns = false;
  if (cols == attrs && rows != attrs) {
    attrs_in_columns = true;  // (1, N, A)：属性在列
  } else if (rows == attrs && cols != attrs) {
    attrs_in_columns = false;  // (1, A, N)：属性在行
  } else {
    out.attribute_mismatch = 1;
    return result;
  }

  const int candidates = attrs_in_columns ? rows : cols;
  out.candidates = candidates;

  const int offset_class = 4 + (config.has_objectness ? 1 : 0);
  const int offset_kpt = offset_class + classes;

  std::vector<PoseDetection> raw;
  raw.reserve(static_cast<std::size_t>(std::min(candidates, 256)));

  for (int i = 0; i < candidates; ++i) {
    const float objectness =
      config.has_objectness ? attribute(data, cols, i, 4, attrs_in_columns) : 1.0F;

    int best_class = -1;
    float best_score = 0.0F;
    for (int c = 0; c < classes; ++c) {
      const float value = attribute(data, cols, i, offset_class + c, attrs_in_columns);
      if (value > best_score) {
        best_score = value;
        best_class = c;
      }
    }
    if (best_class < 0) {
      continue;
    }
    const float score = best_score * objectness;
    if (!std::isfinite(score) || score <= 0.0F || score > 1.0F) {
      ++out.rejected_out_of_range;
      continue;
    }
    if (score < config.conf_threshold) {
      continue;
    }
    if (config.class_filter >= 0 && best_class != config.class_filter) {
      continue;
    }

    // bbox 是 cx,cy,w,h（网络输入像素空间）
    const double cx = attribute(data, cols, i, 0, attrs_in_columns);
    const double cy = attribute(data, cols, i, 1, attrs_in_columns);
    const double bw = attribute(data, cols, i, 2, attrs_in_columns);
    const double bh = attribute(data, cols, i, 3, attrs_in_columns);
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(bw) ||
      !std::isfinite(bh) || bw <= 0.0 || bh <= 0.0)
    {
      continue;
    }

    PoseDetection detection;
    detection.class_id = best_class;
    detection.score = score;
    detection.box = BBoxPx{cx - bw / 2.0, cy - bh / 2.0, cx + bw / 2.0, cy + bh / 2.0};
    detection.keypoints.resize(static_cast<std::size_t>(keypoints));

    for (int k = 0; k < keypoints; ++k) {
      const int base = offset_kpt + 3 * k;
      const double kx = attribute(data, cols, i, base + 0, attrs_in_columns);
      const double ky = attribute(data, cols, i, base + 1, attrs_in_columns);
      const float ks = attribute(data, cols, i, base + 2, attrs_in_columns);
      Keypoint2 & point = detection.keypoints[static_cast<std::size_t>(k)];
      point.score = std::isfinite(ks) ? ks : 0.0F;
      if (!std::isfinite(kx) || !std::isfinite(ky) || point.score < config.keypoint_conf_threshold) {
        continue;  // 保持 NaN：不可用，而不是"坐标为 0"
      }
      if (!inside_content(kx, ky, letterbox)) {
        ++out.keypoints_in_padding;
        continue;
      }
      const Point2 original = unletterbox(Point2{kx, ky}, letterbox);
      // 再按原图范围夹一次：模型偶尔给出略超界的点（框贴着边），这类点参与 PnP
      // 会直接把位姿拉偏，宁可当它不可用。
      if (original.x < -1.0 || original.y < -1.0 ||
        original.x > static_cast<double>(letterbox.src_w) + 1.0 ||
        original.y > static_cast<double>(letterbox.src_h) + 1.0)
      {
        continue;
      }
      point.u = original.x;
      point.v = original.y;
    }

    detection.box = unletterbox(detection.box, letterbox);
    raw.push_back(std::move(detection));
  }

  // 贪心 NMS（复用 detect 的 iou；键点跟随框一起被保留/丢弃）
  std::sort(
    raw.begin(), raw.end(),
    [](const PoseDetection & a, const PoseDetection & b) { return a.score > b.score; });

  const int limit = config.max_detections > 0 ? config.max_detections : 32;
  for (const PoseDetection & candidate : raw) {
    bool suppressed = false;
    for (const PoseDetection & kept : result) {
      if (iou(candidate.box, kept.box) > config.iou_threshold) {
        suppressed = true;
        break;
      }
    }
    if (suppressed) {
      continue;
    }
    result.push_back(candidate);
    if (static_cast<int>(result.size()) >= limit) {
      break;
    }
  }

  out.kept = static_cast<int>(result.size());
  return result;
}
}  // namespace nvwa::servo

#include "nvwa_tr_servo/yolo_postproc.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::servo
{
namespace
{
class Matrix
{
public:
  Matrix(const float * data, int rows, int cols)
  : data_(data), rows_(rows), cols_(cols), transposed_(rows > cols)
  {
  }

  int attribute_count() const { return transposed_ ? cols_ : rows_; }
  int candidate_count() const { return transposed_ ? rows_ : cols_; }

  float at(int attribute, int candidate) const
  {
    // 行主序下的两种布局（这是最容易写错、且**错了也"能跑"**的地方）：
    //   A) (属性, 候选)：内存是 [attr][cand]，步长 = 候选数  -> index = attr * cols_ + cand
    //   B) (候选, 属性)：内存是 [cand][attr]，步长 = 属性数  -> index = cand * cols_ + attr
    // 把 A 当成 B 来读，得到的数字仍在"看起来合理"的范围里（例如 0.93 的置信度会被读成
    // 某个坐标值 634），于是检测框全错、还都通过阈值 —— 上机表现就是"伺服对着空气转"。
    const size_t index = transposed_
      ? static_cast<size_t>(candidate) * static_cast<size_t>(cols_) + static_cast<size_t>(attribute)
      : static_cast<size_t>(attribute) * static_cast<size_t>(cols_) + static_cast<size_t>(candidate);
    return data_[index];
  }

private:
  const float * data_;
  int rows_;
  int cols_;
  bool transposed_;
};
}  // namespace

double iou(const BBoxPx & a, const BBoxPx & b)
{
  const double inter_x1 = std::max(a.x1, b.x1);
  const double inter_y1 = std::max(a.y1, b.y1);
  const double inter_x2 = std::min(a.x2, b.x2);
  const double inter_y2 = std::min(a.y2, b.y2);
  const double inter_w = std::max(0.0, inter_x2 - inter_x1);
  const double inter_h = std::max(0.0, inter_y2 - inter_y1);
  const double inter = inter_w * inter_h;
  const double uni = a.area() + b.area() - inter;
  if (uni <= 0.0) {
    return 0.0;
  }
  return inter / uni;
}

std::vector<Detection> suppress(std::vector<Detection> detections, float iou_threshold, int max_out)
{
  std::sort(
    detections.begin(), detections.end(),
    [](const Detection & a, const Detection & b) { return a.score > b.score; });

  std::vector<Detection> kept;
  kept.reserve(detections.size());
  for (const auto & candidate : detections) {
    bool overlap = false;
    for (const auto & chosen : kept) {
      if (iou(candidate.box, chosen.box) > static_cast<double>(iou_threshold)) {
        overlap = true;
        break;
      }
    }
    if (overlap) {
      continue;
    }
    kept.push_back(candidate);
    if (max_out > 0 && static_cast<int>(kept.size()) >= max_out) {
      break;
    }
  }
  return kept;
}

std::vector<Detection> decode_yolo(
  const float * data, int rows, int cols, const PostprocConfig & config, const Letterbox & box,
  DecodeStats * stats)
{
  std::vector<Detection> detections;
  DecodeStats local;
  local.candidates = rows * cols;
  if (stats != nullptr) {
    *stats = local;
  }
  if (data == nullptr || rows <= 0 || cols <= 0) {
    return detections;
  }
  const Matrix matrix(data, rows, cols);
  const int attribute_count = config.has_objectness ? 5 : 4;
  const int attrs = matrix.attribute_count();
  const int candidates = matrix.candidate_count();
  if (attrs <= attribute_count) {
    return detections;
  }
  const int class_count = attrs - attribute_count;

  for (int candidate = 0; candidate < candidates; ++candidate) {
    const float cx = matrix.at(0, candidate);
    const float cy = matrix.at(1, candidate);
    const float w = matrix.at(2, candidate);
    const float h = matrix.at(3, candidate);
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(w) || !std::isfinite(h) ||
      w <= 0.0F || h <= 0.0F)
    {
      continue;
    }

    int score_offset = 4;
    float objectness = 1.0F;
    if (config.has_objectness) {
      objectness = matrix.at(4, candidate);
      score_offset = 5;
      if (!std::isfinite(objectness) || objectness <= 0.0F) {
        continue;
      }
    }

    int best_class = -1;
    float best_score = 0.0F;
    for (int cls = 0; cls < class_count; ++cls) {
      const float raw = matrix.at(score_offset + cls, candidate);
      if (!std::isfinite(raw)) {
        continue;
      }
      if (raw > best_score) {
        best_score = raw;
        best_class = cls;
      }
    }
    const float score = best_score * objectness;
    // 置信度必须落在 (0, 1]。越界几乎只有两种原因：模型是多类别而配置只给了 1 个类名，
    // 或推理后端按错误的布局解读了输出。两种情况下都不能把框交给控制器 —— 丢弃并计数，
    // 由调用方通过 rejected_out_of_range() 发现"整帧都不对劲"。
    if (!(score > 0.0F) || score > 1.0F + 1e-4F) {
      ++local.rejected_out_of_range;
      continue;
    }
    if (best_class < 0 || score < config.conf_threshold) {
      continue;
    }
    if (config.class_filter >= 0 && best_class != config.class_filter) {
      continue;
    }

    Detection detection;
    detection.class_id = best_class;
    detection.score = score;
    const BBoxPx in_input{cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0};
    detection.box = unletterbox(in_input, box);
    if (!detection.box.valid()) {
      continue;
    }
    detections.push_back(detection);
  }

  detections = suppress(std::move(detections), config.iou_threshold, config.max_detections);
  local.kept = static_cast<int>(detections.size());
  if (stats != nullptr) {
    *stats = local;
  }
  return detections;
}
}  // namespace nvwa::servo

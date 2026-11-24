// YOLO11 **Pose** 输出解码（bbox + 关键点）。纯计算，不碰图像、不碰推理后端。
//
// 为什么不复用 `decode_yolo`
// -------------------------
// 普通 detect 的输出属性数是 `4 + nc`（或带 objectness 时 `5 + nc`），Pose 是
// `4 + nc + 3*k`（每个关键点三个通道：x, y, 可见度）。用 detect 的解码器去解 Pose
// 张量不会报错 —— 它会把关键点通道当成多余的候选维度、或者把别的类的分数当成框，
// 表现是"能出框、点位全错"，且没有任何告警。所以这里**显式声明** `num_classes`
// 与 `keypoint_count`，属性数不符就报 `attribute_mismatch` 而不是猜。
//
// 支持的布局（与 `yolo_postproc` 相同的两种）：
//   A) (1, A, N) —— Ultralytics 官方 Pose ONNX 导出，**属性在行**，A = 4+nc+3k
//   B) (1, N, A) —— 某些转换工具会转置
// 布局由 `rows == A` / `cols == A` 判定；两者都不满足即不匹配。
//
// 坐标空间：Ultralytics 的 Pose 头输出与 bbox **同在网络输入像素空间**（不是 0–1
// 归一化）。关键点与框都用同一份 `Letterbox` 逆映射回原图，保证"框和点属于同一帧、
// 同一次 letterbox"，否则 PnP 会拿到系统性偏移的点。
//
// 关键点质量：每个关键点带模型给的可见度分数。分数低于阈值的点**置为 NaN**
// （不是 0，也不是裁剪到边界），由 PnP 决定"这些点够不够解一个位姿"。
#pragma once

#include <limits>
#include <string>
#include <vector>

#include "nvwa_tr_servo/geometry.hpp"

namespace nvwa::servo
{
struct Keypoint2
{
  double u = std::numeric_limits<double>::quiet_NaN();
  double v = std::numeric_limits<double>::quiet_NaN();
  float score = 0.0F;

  bool usable() const { return std::isfinite(u) && std::isfinite(v); }
};

struct PoseDetection
{
  int class_id = -1;
  float score = 0.0F;
  BBoxPx box;
  std::vector<Keypoint2> keypoints;
};

struct PoseDecodeConfig
{
  int num_classes = 1;
  int keypoint_count = 8;
  float conf_threshold = 0.25F;
  float keypoint_conf_threshold = 0.30F;
  float iou_threshold = 0.45F;
  int max_detections = 32;
  /** 只保留某个类别；<0 表示不限 */
  int class_filter = -1;
  bool has_objectness = false;
};

struct PoseDecodeStats
{
  int candidates = 0;
  int kept = 0;
  int rejected_out_of_range = 0;
  int attribute_mismatch = 0;
  int keypoints_in_padding = 0;
};

int pose_attribute_count(const PoseDecodeConfig & config);

std::vector<PoseDetection> decode_yolo_pose(
  const float * data, int rows, int cols, const PoseDecodeConfig & config,
  const Letterbox & letterbox, PoseDecodeStats * stats = nullptr);
}  // namespace nvwa::servo

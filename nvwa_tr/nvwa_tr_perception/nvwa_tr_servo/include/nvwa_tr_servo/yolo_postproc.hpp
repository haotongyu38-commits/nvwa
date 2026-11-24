// YOLO 输出解码 + NMS。纯计算，输入是推理后端给出的 float 张量（不做任何图像操作）。
// 支持的输出布局（Ultralytics v8/v11 detect 的两种常见形态）：
//   A) (1, 4+nc, N)   —— 官方 ONNX 导出默认，**属性在行**
//   B) (1, N, 4+nc)   —— 某些转换工具会转置
// 布局由维度大小推断（属性数 4+nc 远小于候选数 N），不靠配置项，
// 避免"换了导出方式却忘了改参数"这类只在上机时才暴露的问题。
//
// 不支持：v5 的 objectness 分支（除非显式打开 has_objectness）、分割模型的 mask 分支
// （第二个 output 不属于本函数的输入）。
#pragma once

#include <cstddef>
#include <vector>

#include "nvwa_tr_servo/geometry.hpp"

namespace nvwa::servo
{
struct Detection
{
  int class_id = -1;
  float score = 0.0F;
  BBoxPx box;
};

struct PostprocConfig
{
  float conf_threshold = 0.25F;
  float iou_threshold = 0.45F;
  int max_detections = 32;
  int class_filter = -1;
  bool has_objectness = false;
};

double iou(const BBoxPx & a, const BBoxPx & b);

std::vector<Detection> suppress(std::vector<Detection> detections, float iou_threshold, int max_out);

struct DecodeStats
{
  int candidates = 0;
  int rejected_out_of_range = 0;
  int kept = 0;
};

std::vector<Detection> decode_yolo(
  const float * data, int rows, int cols, const PostprocConfig & config, const Letterbox & box,
  DecodeStats * stats = nullptr);

}  // namespace nvwa::servo

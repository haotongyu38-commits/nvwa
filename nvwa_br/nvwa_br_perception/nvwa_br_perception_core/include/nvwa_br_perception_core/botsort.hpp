// BoT-SORT 风格的 2D 实时关联（8 维卡尔曼预测 + 两阶段 IoU 匹配）。
//
// 参考实现：BoT-SORT（Nir Aharon 等，MIT 许可），完整许可见 licenses/BoT-SORT-MIT.txt。
// 本项目**只借鉴**它的两件东西：
//
// 1. 8 维卡尔曼状态 [cx, cy, w, h, vx, vy, vw, vh] 做运动预测；
// 2. ByteTrack 式"高置信度先配、低置信度只维持已有轨迹、绝不新建"的两阶段关联。
//
// 刻意**不引入**的部分：行人 ReID 特征、YOLOX、相机运动补偿（CMC）。
// 理由：本任务的目标是静止的积木，唯一会动的只有相机，而相机运动由机器人自身位姿已知，
// 不需要靠图像特征去估。
//
// 四条实现约束
// -----------
// 1. **输出同时带 slot_id 与 track_id**：前者用于与世界状态表 join，后者用于跨帧识别身份。
// 2. **关联只用品类，不用颜色**：颜色是当前观测属性，误判或翻面不该打断轨迹。
// 3. **降级按件，不按整帧**：只有缺 image_bbox 的那一件退回几何关联（见 tracking.hpp）。
// 4. **协方差更新后做对称化**（(P+Pᵀ)/2），避免长时间运行后矩阵失去对称性。
#pragma once

#include <array>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "nvwa_facts/config.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

struct BoxDetection {
  std::string slot_id;
  std::array<double, 4> tlbr{{0.0, 0.0, 0.0, 0.0}};
  double score = 0.0;
  int class_id = 0;
};

struct TrackAssignment {
  std::string slot_id;
  int track_id = 0;
  int hits = 0;
};

using KalmanVec = std::array<double, 8>;
using KalmanMat = std::array<std::array<double, 8>, 8>;

class BoTSortRealtimeTracker
{
public:
  explicit BoTSortRealtimeTracker(const common::config::TrackingConfig & config);

  std::vector<TrackAssignment> update(const std::vector<BoxDetection> & detections);

  std::size_t track_count() const;

private:
  struct Track {
    int track_id = 0;
    int class_id = 0;
    std::string slot_id;
    KalmanVec mean{};
    KalmanMat covariance{};
    int hits = 0;
    int missed = 0;

    std::array<double, 4> tlbr() const;
  };

  static std::tuple<std::vector<std::pair<int, int>>, std::vector<int>, std::vector<int>> associate(
    const std::vector<Track> & tracks, const std::vector<BoxDetection> & detections,
    const std::vector<int> & detection_indices, double threshold);

  double high_threshold_;
  double low_threshold_;
  double new_track_threshold_;
  double match_threshold_;
  int max_missed_;
  std::vector<Track> tracks_;
  int next_id_ = 1;
};
}  // namespace nvwa::perception

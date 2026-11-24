// 时序稳定：把逐帧的 3D 事实融合成"操作级"的稳定事实。
//
// 为什么需要这一层
// ---------------
// 单帧点云必然抖动（1 m 处深度噪声 2–3 mm，端点更大），颜色也会偶尔跳变。若行为树
// 直接消费单帧结果，它会看到"位置在 ±10 mm 摆动、颜色偶尔变色"，于是不停重算抓取位姿 ——
// 表现为机械臂"抖着伸手"。本层做三件事：
//
// 1. **EMA 平滑位置与偏航**。偏航用 sin/cos 加权平均，避免 ±π 附近
//    "从 +179° 平滑到 −179°"时的插值灾难（线性平均会走 358° 的长弧）。
// 2. **多帧确认**。连续 min_confirmation_frames 帧都看到才把置信度放大到满值。
// 3. **保留身份**。slot_id 恒不变，另给一个 track_id；两者分开保存的原因见 botsort.hpp。
//
// 刻意**不做**的事
// ---------------
// * **不预测外推**：目标是静止的，把 EMA 结果外推到"下一帧应该在哪"只会制造虚假的新鲜度。
//   新鲜度只能靠时间戳（I2），不能靠模型。
// * **不决定抓哪一件**：排序与取舍属于行为树，视觉只给可抓候选。
// * **不跨品类合并**：350 件与 200 件是两种道具，位置再近也不能融合成一条轨迹。
//
// 两条实现约束
// -----------
// * 输出保留 slot_id，另给 track_id；两者一起进消息。
// * 降级按件：只有缺 image_bbox 的那一件走几何关联。
//
// 本类不持有全局状态之外的东西，单线程调用即可（rclcpp 默认单线程执行器）。
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/botsort.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

class PieceTracker
{
public:
  explicit PieceTracker(const common::config::TrackingConfig & config = common::config::TrackingConfig{});

  const common::config::TrackingConfig & config() const;

  // 断链阈值（秒）：显式配置 >0 时优先，否则按 frame_rate 推导成
  // kBlendGapFrames 个标称帧间隔。必须与相机实际帧率同量级，否则
  // 5 FPS 相机配 30 FPS 阈值会让轨迹每帧都被判"断链"而重置。
  static constexpr double kBlendGapFrames = 3.0;
  double blend_gap_threshold() const;

  // max_blend_lag_s > 0 时：若融合后的有效时刻会比当前帧旧超过该预算，
  // 就放弃融合、直接返回当前观测（新鲜度优先于平滑）。
  static common::PieceObservation blend(
    const common::PieceObservation & previous, const common::PieceObservation & current,
    double alpha, double previous_measurement_stamp_s = -1.0, double max_blend_lag_s = 0.0);

  std::vector<common::PieceObservation> update(
    const std::vector<common::PieceObservation> & observations, double now_s);

  void reset();
  void reset_slot(const std::string & slot_id);

  std::size_t track_count() const;

private:
  struct Smoothed {
    std::string slot_id;
    common::PieceObservation observation;
    std::string track_id;
    // 最近一次**原始**（未融合）观测的采集时刻。blend() 用它算相邻帧间隔 dt，
    // 不能用 observation.stamp_s（那是融合后的有界时刻，反过来算会自我累积）。
    double last_measurement_stamp_s = -1.0;
    int hits = 1;
    int missed = 0;
  };

  std::map<std::string, std::string> assign_track_ids(
    const std::vector<common::PieceObservation> & observations);

  std::string allocate_track_id();

  bool compatible(
    const common::PieceObservation & previous, const common::PieceObservation & current) const;

  common::config::TrackingConfig config_;
  std::map<std::string, Smoothed> tracks_;
  std::optional<BoTSortRealtimeTracker> backend_;
  int next_track_id_ = 1;
};
}  // namespace nvwa::perception

#include "nvwa_br_perception_core/tracking.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include "nvwa_facts/contracts.hpp"
namespace nvwa::perception
{
  namespace
  {
    std::string format_track_id(int value)
    {
      char buffer[32];
      std::snprintf(buffer, sizeof(buffer), "track-%03d", value);
      return std::string(buffer);
    }

    common::PieceObservation with_confidence(
        const common::PieceObservation &observation, double confidence, const std::string &track_id)
    {
      common::PieceObservation result = observation;
      result.confidence = std::max(0.0, std::min(1.0, confidence));
      if (!track_id.empty())
      {
        result.track_id = track_id;
      }
      return result;
    }
  } // namespace

  PieceTracker::PieceTracker(const common::config::TrackingConfig &config)
      : config_(config)
  {
    if (config_.backend == "botsort")
    {
      backend_.emplace(config_);
    }
  }

  const common::config::TrackingConfig &PieceTracker::config() const
  {
    return config_;
  }

  double PieceTracker::blend_gap_threshold() const
  {
    if (config_.blend_max_gap_s > 0.0)
    {
      return config_.blend_max_gap_s;
    }
    // frame_rate 是**标称**帧率配置（vision.yaml → tracking.frame_rate），
    // 必须按现场相机实际频率填写；写错就会让阈值与实际节拍脱节。
    const double fps = config_.frame_rate > 0 ? static_cast<double>(config_.frame_rate) : 15.0;
    return kBlendGapFrames / fps;
  }

  std::size_t PieceTracker::track_count() const
  {
    return tracks_.size();
  }

  std::string PieceTracker::allocate_track_id()
  {
    const std::string track_id = format_track_id(next_track_id_);
    ++next_track_id_;
    return track_id;
  }

  bool PieceTracker::compatible(
      const common::PieceObservation &previous, const common::PieceObservation &current) const
  {
    if (previous.kind != current.kind)
    {
      return false;
    }
    const double jump = (previous.pose.position - current.pose.position).norm();
    return jump <= config_.association_distance_m;
  }

  common::PieceObservation PieceTracker::blend(
      const common::PieceObservation &previous, const common::PieceObservation &current, double alpha,
      double previous_measurement_stamp_s, double max_blend_lag_s)
  {
    const double weight = std::max(0.0, std::min(1.0, alpha));
    // 新鲜度优先于平滑：若融合后的有效时刻会超出龄期预算，融合出来的事实
    // 一出场就被门控判过期，等于"平滑换来永远不可抓"。这时不融合，报当前帧。
    // 低帧率（5 FPS）下这正是让事实保持可用的关键分支。
    if (max_blend_lag_s > 0.0)
    {
      const double previous_measurement =
          (previous_measurement_stamp_s >= 0.0) ? previous_measurement_stamp_s : previous.stamp_s;
      const double gap = std::max(0.0, current.stamp_s - previous_measurement);
      const double lag = (weight > 0.0) ? (1.0 - weight) / weight * gap : gap;
      if (lag > max_blend_lag_s)
      {
        return current;
      }
    }
    const common::Vec3 &old_position = previous.pose.position;
    const common::Vec3 &new_position = current.pose.position;
    const common::Vec3 position{
        old_position.x * (1.0 - weight) + new_position.x * weight,
        old_position.y * (1.0 - weight) + new_position.y * weight,
        old_position.z * (1.0 - weight) + new_position.z * weight};
    // 偏航用 sin/cos 加权：直接对角度做线性平均会在 ±π 附近走 358° 的长弧，
    // 表现为"件明明没转，夹爪却原地转一大圈"。
    const double yaw = std::atan2(
        (1.0 - weight) * std::sin(previous.pose.yaw) + weight * std::sin(current.pose.yaw),
        (1.0 - weight) * std::cos(previous.pose.yaw) + weight * std::cos(current.pose.yaw));

    const common::Vec3 &top_old = previous.top_pose.position;
    const common::Vec3 &top_new = current.top_pose.position;
    const common::Vec3 top_position{
        top_old.x * (1.0 - weight) + top_new.x * weight,
        top_old.y * (1.0 - weight) + top_new.y * weight,
        top_old.z * (1.0 - weight) + top_new.z * weight};

    common::PieceObservation merged = current;
    // 融合后的位置含**旧**帧成分，所以它的观测时刻不能冒称"最新一帧的测量"
    // （缺陷 A2：pipeline 的龄期门控会因此看不出这是掺了旧数据的值）。
    //
    // 但**不能用链式 min(previous.stamp_s, current.stamp_s)**：那是单调取小，
    // 首帧之后 stamp 就永久冻结在第一次观测时刻，龄期只增不减 —— 任何被连续
    // 跟踪超过 pose_max_age_s 的件都会永久被判为过期（conf=0 / L3_PRIOR /
    // graspable=false），表现为"能看到方块但永远不可抓"。
    //
    // 诚实且有界的做法：EMA 的有效观测时刻 = 各成分时刻的**加权平均**。
    // 稳态下每个新样本的权重是 alpha，(1-alpha) 留在历史里，平均滞后收敛到
    //   mean_lag = (1 - alpha) / alpha * dt     （dt = 相邻两次原始观测的间隔）
    // 并且夹在 [上一次原始观测, 当前观测] 之间：既不会比最新帧更新，也不会倒退到
    // 第一次观测。alpha=0.55、10 Hz 时滞后 ≈ 82 ms，30 Hz 时 ≈ 27 ms。
    const double raw_previous =
        (previous_measurement_stamp_s >= 0.0) ? previous_measurement_stamp_s : previous.stamp_s;
    const double dt = std::max(0.0, current.stamp_s - raw_previous);
    const double mean_lag = (weight > 0.0) ? (1.0 - weight) / weight * dt : dt;
    merged.stamp_s =
        std::min(current.stamp_s, std::max(current.stamp_s - mean_lag, raw_previous));
    merged.pose =
        common::Pose3{position, current.pose.roll, current.pose.pitch, yaw, current.pose.frame_id};
    merged.top_pose = common::Pose3{
        top_position, current.top_pose.roll, current.top_pose.pitch, current.top_pose.yaw,
        current.top_pose.frame_id};
    return merged;
  }

  std::map<std::string, std::string> PieceTracker::assign_track_ids(
      const std::vector<common::PieceObservation> &observations)
  {
    std::map<std::string, std::string> result;
    if (!backend_.has_value() || observations.empty())
    {
      return result;
    }

    std::vector<BoxDetection> boxes;
    boxes.reserve(observations.size());
    for (const common::PieceObservation &observation : observations)
    {
      if (!observation.image_bbox.has_value())
      {
        // 单件降级：缺框时本帧不参与 2D 关联，由 update() 沿用旧 track_id 或新建。
        // **不整帧降级**：其余有框的件照常用 IoU 关联。
        continue;
      }
      BoxDetection box;
      box.slot_id = observation.id;
      box.tlbr = std::array<double, 4>{{static_cast<double>((*observation.image_bbox)[0]),
                                        static_cast<double>((*observation.image_bbox)[1]),
                                        static_cast<double>((*observation.image_bbox)[2]),
                                        static_cast<double>((*observation.image_bbox)[3])}};
      // score 夹到 [0.01, 1]：0 分会落进"低置信度"以下的第三档（低阈值也够不到），
      // 于是这个框既不能新建也不能续命 —— 一个真实存在但置信度极低的观测会静默消失。
      box.score = std::max(0.01, std::min(1.0, observation.confidence));
      box.class_id = static_cast<int>(observation.kind);
      boxes.push_back(box);
    }
    const std::vector<TrackAssignment> assignments = backend_->update(boxes);
    int largest_assigned = 0;
    for (const TrackAssignment &assignment : assignments)
    {
      result[assignment.slot_id] = format_track_id(assignment.track_id);
      largest_assigned = std::max(largest_assigned, assignment.track_id);
    }
    // **两个编号源的撞号修复**：2D 关联器（BoT-SORT）与几何降级路径各自分配 id，
    // 而且都从 1 开始。若不把几何计数器推到 2D 已用过的编号之后，
    // "有框的那件"和"缺框的那件"会同时拿到 "track-001" —— 消费方按 track_id 归档时
    // 会把两条不同的轨迹合并成一条，表现为"两件东西的位姿互相打架"。
    if (largest_assigned >= next_track_id_)
    {
      next_track_id_ = largest_assigned + 1;
    }
    return result;
  }
  std::vector<common::PieceObservation> PieceTracker::update(
      const std::vector<common::PieceObservation> &observations, double now_s)
  {
    // now_s 在本层只用于语义完整性（时间戳已经由观测自带）；保留参数是为了与
    // pipeline 的调用约定一致，将来若要加"跨帧时间差门控"不必改签名。
    (void)now_s;
    std::set<std::string> seen;
    const std::map<std::string, std::string> track_ids = assign_track_ids(observations);
    for (const common::PieceObservation &observation : observations)
    {
      const std::string &slot_id = observation.id;
      seen.insert(slot_id);
      std::string track_id;
      const auto assigned = track_ids.find(slot_id);
      if (assigned != track_ids.end())
      {
        track_id = assigned->second;
      }
      const auto entry = tracks_.find(slot_id);
      bool has_previous = entry != tracks_.end();
      if (has_previous && !compatible(entry->second.observation, observation))
      {
        // 同一槽位换了一件东西（或跳变得太远）-> 视为新目标，重置平滑状态。
        // 不重置的话，EMA 会把两件不同东西的位置平均到一起，给出一个"介于两者之间"的
        // 位姿 —— 抓过去正好抓空。
        has_previous = false;
      }
      if (has_previous && entry->second.last_measurement_stamp_s >= 0.0 &&
          observation.stamp_s - entry->second.last_measurement_stamp_s > blend_gap_threshold())
      {
        // 观测断链（中间没有连续帧）：把旧样本 EMA 进来只会产出一条"掺了旧数据"的事实，
        // 它的诚实时刻会落在旧帧上 -> 龄期门控判过期 -> 永远不可抓。
        // 断链按新目标处理：位置只来自当前帧，时刻就是当前帧。
        has_previous = false;
      }

      if (!has_previous)
      {
        if (track_id.empty())
        {
          track_id = allocate_track_id();
        }
        Smoothed smoothed;
        smoothed.slot_id = slot_id;
        smoothed.observation = observation;
        smoothed.track_id = track_id;
        smoothed.last_measurement_stamp_s = observation.stamp_s;
        smoothed.hits = 1;
        smoothed.missed = 0;
        tracks_[slot_id] = smoothed;
      }
      else
      {
        Smoothed &previous = entry->second;
        // 用**上一次原始观测**的时刻算帧间隔：previous.observation.stamp_s 是融合后的
        // 有界时刻，拿它再算 dt 会让滞后自我累积（越算越旧）。
        previous.observation = blend(
            previous.observation, observation, config_.ema_alpha, previous.last_measurement_stamp_s,
            config_.max_blend_lag_s);
        previous.last_measurement_stamp_s = observation.stamp_s;
        previous.hits += 1;
        previous.missed = 0;
        if (!track_id.empty())
        {
          previous.track_id = track_id;
        }
      }

      // 置信度按"看到过几帧"缩放：第 1 帧只给 1/min_frames，避免单帧噪声直接驱动动作。
      Smoothed &current = tracks_[slot_id];
      const double ramp = std::min(
          1.0, static_cast<double>(current.hits) /
                   static_cast<double>(std::max(1, config_.min_confirmation_frames)));
      current.observation =
          with_confidence(current.observation, current.observation.confidence * ramp, current.track_id);
    }

    // 未被看到的轨迹衰老与淘汰。
    for (auto iterator = tracks_.begin(); iterator != tracks_.end();)
    {
      if (seen.find(iterator->first) != seen.end())
      {
        ++iterator;
        continue;
      }
      iterator->second.missed += 1;
      if (iterator->second.missed > config_.max_missed_frames)
      {
        iterator = tracks_.erase(iterator);
      }
      else
      {
        ++iterator;
      }
    }

    std::vector<common::PieceObservation> stable;
    stable.reserve(tracks_.size());
    for (const auto &entry_pair : tracks_)
    {
      const Smoothed &entry = entry_pair.second;
      if (entry.missed == 0 && seen.find(entry.observation.id) != seen.end())
      {
        stable.push_back(entry.observation);
      }
    }
    return stable;
  }

  void PieceTracker::reset()
  {
    tracks_.clear();
  }

  void PieceTracker::reset_slot(const std::string &slot_id)
  {
    tracks_.erase(slot_id);
  }
} // namespace nvwa::perception

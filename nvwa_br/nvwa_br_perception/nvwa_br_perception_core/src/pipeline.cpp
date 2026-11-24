#include "nvwa_br_perception_core/pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>
#include <stdexcept>

#include "nvwa_facts/rules.hpp"

namespace nvwa::perception
{
  namespace
  {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kTwoPi = 6.28318530717958647692;

    std::string format_fixed(double value, int decimals)
    {
      char buffer[64];
      std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
      return std::string(buffer);
    }

  } // namespace

  // ---------------------------------------------------------------------------
  // StationarityMonitor
  // ---------------------------------------------------------------------------
  StationarityMonitor::StationarityMonitor(
      double required_s, double linear_tolerance_m, double angular_tolerance_rad)
      : required_s_(required_s),
        linear_tolerance_m_(linear_tolerance_m),
        angular_tolerance_rad_(angular_tolerance_rad)
  {
  }

  void StationarityMonitor::update(const common::Pose3 &pose, double stamp_s)
  {
    if (!last_pose_.has_value())
    {
      // 第一帧：把"开始计时"定在这一帧。注意此时 stationary_for 给的是 0，
      // 因为 now-still_since = 0 —— 与 Python 版行为一致（不默认"已经静止很久"）。
      last_pose_ = pose;
      last_stamp_ = stamp_s;
      still_since_ = stamp_s;
      return;
    }

    const bool moved = (pose.position - last_pose_->position).norm() > linear_tolerance_m_;
    // 用 |yaw 差| 的环形距离，避免 ±π 跳变被当成大转动（179° -> -179° 实际只差 2°）。
    const double raw_delta = pose.yaw - last_pose_->yaw;
    double wrapped = std::fmod(raw_delta + kPi, kTwoPi);
    if (wrapped < 0.0)
    {
      wrapped += kTwoPi;
    }
    const double delta_yaw = std::fabs(wrapped - kPi);
    const bool rotated = delta_yaw > angular_tolerance_rad_;

    if (moved || rotated)
    {
      still_since_ = stamp_s; // 重新开始计时
    }
    last_pose_ = pose;
    last_stamp_ = stamp_s;
  }

  double StationarityMonitor::stationary_for(double now_s) const
  {
    if (!still_since_.has_value())
    {
      return 0.0;
    }
    return std::max(0.0, now_s - *still_since_);
  }

  bool StationarityMonitor::is_stationary(std::optional<double> now_s) const
  {
    const double now = now_s.has_value() ? *now_s : last_stamp_;
    return stationary_for(now) >= required_s_;
  }

  double StationarityMonitor::required_s() const
  {
    return required_s_;
  }

  double StationarityMonitor::linear_tolerance_m() const
  {
    return linear_tolerance_m_;
  }

  double StationarityMonitor::angular_tolerance_rad() const
  {
    return angular_tolerance_rad_;
  }

  void StationarityMonitor::reset()
  {
    last_pose_.reset();
    still_since_.reset();
    last_stamp_ = 0.0;
  }

  // ---------------------------------------------------------------------------
  // VisionPipeline
  // ---------------------------------------------------------------------------
  namespace
  {
  // 把 scheme.pose_max_age_s 注入跟踪层的融合预算：融合只允许在不把事实
  // 推出龄期门控的前提下进行。配置里显式写了 >0 时以配置为准。
  common::config::TrackingConfig with_age_budget(
      common::config::TrackingConfig tracking, double pose_max_age_s)
  {
    if (tracking.max_blend_lag_s <= 0.0 && pose_max_age_s > 0.0) {
      tracking.max_blend_lag_s = pose_max_age_s;
    }
    return tracking;
  }
  }  // namespace

  VisionPipeline::VisionPipeline(const common::config::VisionConfig &config, common::TeamColor team)
      : config_(config),
        team_(team),
        color_([&config]()
               {
    common::color::ColorModelOptions options;
    // 面级判据（术语 13 的直接后果）来自配置；单像素冷启动门限同样来自配置。
    // 二者**必须**都取配置，否则"配置文件说一套、模型用另一套"，
    // 而赛前调参时改的是 YAML。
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
    // 颜色自标定：有红/蓝参考样本时校准参考色度，后续分类用距离（对光照/白平衡鲁棒）。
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
    return model; }()),
        box_(config.operators.box),
        top_face_(config.operators.top, color_),
        slot_(config.operators.slot),
        hole_(config.operators.hole),
        ball_(config.operators.ball),
        logo_(config.operators.logo),
        transfer_(config.operators.transfer, box_, top_face_),
        tracker_(with_age_budget(config.tracking, config.pose_max_age_s)),
        events_(config.events),
        stationarity_(config.static_before_measurement_s, 0.010, 0.0175)
  {
    // 头部相机是底盘固定外参 -> 可以静态注册；
    // 腕部相机必须运行时查 TF（**不要注册进来**：混用会得到一个"看起来能动但其实冻结"
    // 的外参，是最难查的一类 bug）。
    frames_.broadcast(
        config_.base_frame, config_.head_frame,
        common::tf::Transform::from_rpy(
            config_.head_to_base.translation, config_.head_to_base.rpy[0], config_.head_to_base.rpy[1],
            config_.head_to_base.rpy[2]));
    register_slots();
  }
  const common::config::VisionConfig &VisionPipeline::config() const
  {
    return config_;
  }

  common::TeamColor VisionPipeline::team() const
  {
    return team_;
  }

  const common::color::ChromaticityColorModel &VisionPipeline::color() const
  {
    return color_;
  }

  const BoxOperator &VisionPipeline::box() const
  {
    return box_;
  }

  const TopFaceOperator &VisionPipeline::top_face() const
  {
    return top_face_;
  }

  const SlotOperator &VisionPipeline::slot() const
  {
    return slot_;
  }

  const HoleOperator &VisionPipeline::hole() const
  {
    return hole_;
  }

  const BallOperator &VisionPipeline::ball() const
  {
    return ball_;
  }

  const LogoOperator &VisionPipeline::logo() const
  {
    return logo_;
  }

  const TransferOperator &VisionPipeline::transfer() const
  {
    return transfer_;
  }

  const PieceTracker &VisionPipeline::tracker() const
  {
    return tracker_;
  }

  const EventDeriver &VisionPipeline::events() const
  {
    return events_;
  }

  const StationarityMonitor &VisionPipeline::stationarity() const
  {
    return stationarity_;
  }

  const common::WorldStateTable &VisionPipeline::world() const
  {
    return world_;
  }

  common::WorldStateTable &VisionPipeline::mutable_world()
  {
    return world_;
  }

  const common::tf::FrameGraph &VisionPipeline::frames() const
  {
    return frames_;
  }

  void VisionPipeline::register_slots()
  {
    // 把可穷举的状态空间预注册为 UNKNOWN。
    //
    // R1 修正：只注册 BR 能观测的三类区域（传递区/基座/自身位姿）+ 建塔处。
    // 储存区与 5×5 棋盘**不注册** —— 它们属 TR 职责（3.4.1），注册进来会被行为树
    // 误当成可执行任务。VisionConfig::validate() 也会拒绝这类配置。
    for (const auto &group_entry : config_.world_slots)
    {
      world_.register_slots(group_entry.first, group_entry.second, ttl(group_entry.first));
    }
    for (const common::TowerSlot &tower : config_.towers)
    {
      world_.register_slots(common::SlotGroup::TOWER, {tower.id}, ttl("tower"));
    }
  }

  double VisionPipeline::ttl(const std::string &group) const
  {
    const auto entry = config_.ttls.find(group);
    if (entry == config_.ttls.end())
    {
      // 配置校验已经保证四个槽组的 TTL 都存在；这里兜底给 0（=立刻过期）而不是
      // 一个"看起来合理"的默认值：0 会让记录立刻退化为 UNKNOWN，
      // 表现为"什么都记不住"，比"用错一个 TTL 却一切正常"更容易被发现。
      return 0.0;
    }
    return entry->second;
  }

  void VisionPipeline::update_base_pose(const common::Pose3 &pose, double stamp_s)
  {
    stationarity_.update(pose, stamp_s);
  }

  std::pair<std::vector<common::PieceObservation>, std::vector<OperatorResult>>
  VisionPipeline::observe_transfer(
      const std::vector<PieceCandidate> &candidates, double now_s)
  {
    std::vector<OperatorResult> results;
    std::vector<common::PieceObservation> raw;
    const double static_for = stationarity_.stationary_for(now_s);
    const bool is_static = static_for >= config_.static_before_measurement_s;

    const std::size_t limit = static_cast<std::size_t>(std::max(
        0, config_.operators.transfer.max_components));
    const std::size_t count = std::min(candidates.size(), limit);
    results.reserve(count);
    raw.reserve(count);

    for (std::size_t index = 0; index < count; ++index)
    {
      const PieceCandidate &candidate = candidates[index];
      if (!is_static)
      {
        // I1 未满足：连算都不算，直接给 UNKNOWN。省算力，且明确告诉上层"先停稳"。
        OperatorResult result = make_unknown(
            "O_transfer", "NOT_STATIC",
            "静止 " + format_fixed(static_for, 2) + "s < " +
                format_fixed(config_.static_before_measurement_s, 2) + "s");
        results.push_back(result);
        last_results_[candidate.slot_id] = result;
        write_unknown(common::SlotGroup::TRANSFER, candidate.slot_id, now_s, "NOT_STATIC");
        continue;
      }

      const std::pair<OperatorResult, std::optional<common::PieceObservation>> analyzed =
          transfer_.analyze(candidate, team_);
      OperatorResult analyzed_result = analyzed.first;
      // 标注观测时刻：没有它的结果无法参与"动作后验证"（见 verify_prediction）。
      analyzed_result.stamp_s = now_s;
      results.push_back(analyzed_result);
      last_results_[candidate.slot_id] = analyzed_result;
      if (!analyzed.second.has_value())
      {
        write_unknown(
            common::SlotGroup::TRANSFER, candidate.slot_id, now_s,
            analyzed.first.reason.has_value() ? analyzed.first.reason->code : "FIT_REJECTED");
        continue;
      }
      raw.push_back(*analyzed.second);
    }

    // 融合（EMA + 多帧确认）。
    const std::vector<common::PieceObservation> stable = tracker_.update(raw, now_s);
    for (const common::PieceObservation &observation : stable)
    {
      pieces_[observation.id] = observation;
      common::SlotRecord record;
      record.group = common::to_string(common::SlotGroup::TRANSFER);
      record.slot_id = observation.id;
      record.state = piece_state_label(observation);
      record.confidence = observation.confidence;
      record.stamp_s = observation.stamp_s;
      record.source_level = observation.source_level;
      record.ttl_s = ttl("transfer");
      record.detail = "O_transfer;stack=" + std::to_string(observation.stack_index) + ";track=" +
                      observation.track_id;
      world_.update(record);
    }
    return {stable, results};
  }

  void VisionPipeline::observe_empty(
      common::SlotGroup group, const std::string &slot_id, double now_s, double confidence,
      common::SourceLevel source_level)
  {
    observe_empty(common::to_string(group), slot_id, now_s, confidence, source_level);
  }

  void VisionPipeline::observe_empty(
      const std::string &group, const std::string &slot_id, double now_s, double confidence,
      common::SourceLevel source_level)
  {
    if (!(confidence >= 0.0 && confidence <= 1.0))
    {
      // 显式失败：置信度越界的 EMPTY 会让"这一格确认是空的"变成一个无法追溯的断言。
      throw std::invalid_argument("EMPTY 观测的置信度必须在 [0, 1]");
    }
    pieces_.erase(slot_id);
    common::SlotRecord record;
    record.group = group;
    record.slot_id = slot_id;
    record.state = "EMPTY";
    record.confidence = confidence;
    record.stamp_s = now_s;
    record.source_level = source_level;
    record.ttl_s = ttl(group);
    record.detail = "EMPTY_CONFIRMED";
    world_.update(record);
  }

  OperatorResult VisionPipeline::observe_tower(
      const std::string &tower_id, const std::vector<common::Vec3> &points,
      std::optional<double> view_angle_deg, double now_s, common::UpFace top_face,
      std::optional<double> base_z_m, std::optional<common::Vec3> zone_center_xy)
  {
    const common::TowerSlot &tower = config_.tower(tower_id);
    // 底面高度必须与 points 同系：points 是 base_link，底面高度就应是 base_link 下的值。
    // 旧实现把 config 里的 map 绝对高度（L1=0.6/L2=0.9）直接拿来和 base_link 点的 z 相减，
    // 机器人在坡道/L2 时两者差 0.3–0.9 m，会静默算出错误总高。
    const double base_z = base_z_m.value_or(tower.floor_z_m);
    OperatorResult result =
        slot_.inspect_cloud(points, base_z, view_angle_deg, top_face, zone_center_xy);
    result.stamp_s = now_s;
    last_results_["tower:" + tower_id] = result;

    if (!result.ok())
    {
      towers_.erase(tower_id);
      if (result.truth == common::TruthValue::FALSE)
      {
        // FALSE（看清了但不合格）也要落表：行为树需要知道"这里有座错序的塔"。
        // 落表要用状态枚举的**文本**，否则会写出 "TowerState.WRONG_ORDER" 这种字符串，
        // 行为树永远匹配不上。
        common::SlotRecord record;
        record.group = common::to_string(common::SlotGroup::TOWER);
        record.slot_id = tower_id;
        record.state = result.payload.state_label().empty() ? common::to_string(
                                                                  common::TowerState::OCCUPIED_OR_INVALID)
                                                            : result.payload.state_label();
        record.confidence = result.confidence();
        record.stamp_s = now_s;
        record.source_level = result.source_level();
        record.ttl_s = ttl("tower");
        record.detail = result.reason.has_value() ? result.reason->code : "INVALID";
        world_.update(record);
      }
      else
      {
        write_unknown(
            common::SlotGroup::TOWER, tower_id, now_s,
            result.reason.has_value() ? result.reason->code : "FIT_REJECTED");
      }
      return result;
    }

    common::TowerObservation observation;
    observation.slot = tower;
    observation.state = result.payload.state.value_or(common::TowerState::UNKNOWN);
    observation.height_m = result.payload.height_m.value_or(0.0);
    observation.top_edge_m = result.payload.top_edge_m.value_or(0.0);
    observation.footprint_m = result.payload.footprint_m.value_or(0.0);
    observation.verticality_deg = result.payload.verticality_deg.value_or(0.0);
    observation.verticality_valid = result.payload.verticality_valid;
    observation.top_face = result.payload.top_face.value_or(common::UpFace::UNKNOWN);
    observation.top_face_team =
        common::usable_for_scoring(observation.top_face)
            ? common::up_face_color(observation.top_face)
            : common::TeamColor::UNKNOWN;
    observation.layers = result.payload.layers;
    observation.layer_centers = result.payload.layer_centers;
    observation.confidence = result.confidence();
    observation.source_level = result.source_level();
    observation.stamp_s = now_s;
    observation.residual = result.residual();
    observation.structurally_complete = result.payload.structurally_complete.value_or(false);
    observation.alignment_verified = result.payload.alignment_verified;
    observation.alignment_reason = result.payload.alignment_reason;
    // P0-1：结构事实只刷新结构自己的时刻。
    observation.structure_observed_at_s = now_s;
    towers_[tower_id] = observation;
    common::SlotRecord record;
    record.group = common::to_string(common::SlotGroup::TOWER);
    record.slot_id = tower_id;
    record.state = common::to_string(observation.state);
    record.confidence = observation.confidence;
    record.stamp_s = now_s;
    record.source_level = observation.source_level;
    record.ttl_s = ttl("tower");
    record.detail = "h=" + format_fixed(observation.height_m, 3) + "m;top_edge=" +
                    format_fixed(observation.top_edge_m, 3) + "m;verticality=" +
                    (observation.verticality_valid
                         ? format_fixed(observation.verticality_deg, 2) + "deg"
                         : std::string("n/a")) +
                    ";alignment=" +
                    (observation.alignment_verified ? "VERIFIED" : observation.alignment_reason);
    world_.update(record);
    return result;
  }

  bool VisionPipeline::update_tower_alignment(const common::TowerAlignmentSnapshot & snapshot)
  {
    const auto tower_it = towers_.find(snapshot.tower_slot);
    if (tower_it == towers_.end())
    {
      // 对齐事实不能创造结构事实：塔不存在说明这一轮结构也没建起来，
      // 此时写入一条"对齐合格"是无根的。让调用方先 observe_tower。
      return false;
    }
    common::TowerObservation & observation = tower_it->second;
    observation.alignment_pair_count = snapshot.required_pairs;
    observation.alignment_pair_verified = snapshot.verified_pairs;
    observation.alignment_verified = snapshot.verified;
    observation.alignment_precise = true;
    observation.alignment_reason = snapshot.verified ? std::string() : snapshot.reason;
    // P0-1：对齐事实**只**刷新对齐自己的时刻，绝不顶整座塔的 stamp_s。
    // 旧实现用 std::max 把整塔时刻拉到对齐时刻，于是"只重测了对齐、根本没重测
    // 结构"的塔在 apply_tower_age_gate 眼里变成刚看过的新塔 —— A3 被绕过。
    // 一个子事实变新，不能让另一个早已过期的子事实复活。
    if (snapshot.stamp_s > 0.0)
    {
      observation.alignment_observed_at_s = snapshot.stamp_s;
    }
    tower_alignments_[snapshot.tower_slot] = snapshot;
    return true;
  }

  std::optional<common::TowerAlignmentSnapshot> VisionPipeline::tower_alignment(
      const std::string & tower_id) const
  {
    const auto it = tower_alignments_.find(tower_id);
    if (it == tower_alignments_.end())
    {
      return std::nullopt;
    }
    return it->second;
  }

  void VisionPipeline::invalidate_tower_alignment(
      const std::string & tower_id, const std::string & reason)
  {
    // 1) 让塔事实上的对齐结论立刻变成"未验证 + 原因"。
    //    注意**不动 structurally_complete**：结构是不是三层齐全，与这一轮有没有
    //    测出层间几何是两件事。把结构一起打掉会让行为树以为塔塌了。
    const auto tower_it = towers_.find(tower_id);
    if (tower_it != towers_.end())
    {
      tower_it->second.alignment_verified = false;
      tower_it->second.alignment_precise = false;
      tower_it->second.alignment_pair_verified = 0;
      tower_it->second.alignment_reason = reason.empty() ? "ALIGNMENT_STALE" : reason;
    }
    // 2) 旧快照作废：generation 递增，便于消费方区分"这一轮的结论"。
    auto snapshot_it = tower_alignments_.find(tower_id);
    if (snapshot_it != tower_alignments_.end())
    {
      common::TowerAlignmentSnapshot & snapshot = snapshot_it->second;
      ++snapshot.generation;
      snapshot.verified = false;
      snapshot.complete = false;
      snapshot.verified_pairs = 0;
      snapshot.pairs.clear();
      snapshot.reason = reason.empty() ? "ALIGNMENT_STALE" : reason;
    }
  }

  OperatorResult VisionPipeline::observe_top_face(
      const std::string &slot_id, const std::vector<common::Vec3> &points,
      std::optional<double> view_angle_deg, const common::ObservationTime &time,
      const ColorProbe &color_probe)
  {
    if (!time.observed_valid())
    {
      // 没有采集时刻 = 不知道这是哪一帧的数据。**绝不**拿处理时刻顶替：
      // 那会让事实永远显示"刚刚采集"，且无法与 TF / 动作后观测对齐。
      OperatorResult unknown = make_unknown(
          "O_top", "OBSERVED_TIME_INVALID", "缺少传感器采集时刻，只有处理时刻");
      unknown.stamp_s = time.processed_at_s;
      last_results_["top:" + slot_id] = unknown;
      write_unknown(common::SlotGroup::TRANSFER, slot_id, time.processed_at_s,
                    "OBSERVED_TIME_INVALID");
      return unknown;
    }
    const double now_s = time.processed_at_s;      // 只用于静止门限与龄期判断
    const double observed_s = time.observed_at_s;  // 写进事实的时刻
    const double static_for = stationarity_.stationary_for(now_s);
    if (static_for < config_.static_before_measurement_s)
    {
      // 腕部相机举到 1.6 m 时机器人几乎一定在动：未静止的位姿不给精测。
      OperatorResult result = make_unknown(
          "O_top", "NOT_STATIC",
          "静止 " + format_fixed(static_for, 2) + "s < " +
              format_fixed(config_.static_before_measurement_s, 2) + "s");
      last_results_["top:" + slot_id] = result;
      write_unknown(common::SlotGroup::TRANSFER, slot_id, now_s, "NOT_STATIC");
      return result;
    }

    OperatorResult result = top_face_.analyze(points, view_angle_deg, color_probe, team_);
    result.stamp_s = observed_s;
    last_results_["top:" + slot_id] = result;
    if (!result.ok())
    {
      write_unknown(
          common::SlotGroup::TRANSFER, slot_id, now_s,
          result.reason.has_value() ? result.reason->code : "FIT_REJECTED");
      return result;
    }

    const common::UpFace up_face = result.payload.up_face.value_or(common::UpFace::UNKNOWN);
    const auto previous = pieces_.find(slot_id);
    if (previous != pieces_.end())
    {
      // 覆盖已有事实（同一件的朝向变了），而不是再造一条。
      common::PieceObservation updated = previous->second;
      updated.color = common::usable_for_scoring(up_face) ? common::up_face_color(up_face)
                                                          : previous->second.color;
      updated.up_face = up_face;
      updated.confidence = std::min(previous->second.confidence, result.confidence());
      updated.source_level = result.source_level();
      updated.stamp_s = observed_s;
      updated.flip = result.payload.flip;
      updated.residual = result.residual();
      pieces_[slot_id] = updated;

      common::SlotRecord record;
      record.group = common::to_string(common::SlotGroup::TRANSFER);
      record.slot_id = slot_id;
      record.state = piece_state_label(updated);
      record.confidence = result.confidence();
      record.stamp_s = observed_s;
      record.source_level = result.source_level();
      record.ttl_s = ttl("transfer");
      record.detail = "O_top;up_face=" + common::to_string(up_face);
      world_.update(record);
    }
    return result;
  }

  OperatorResult VisionPipeline::observe_tower_top_face(
      const std::string &tower_id, const std::vector<common::Vec3> &points,
      std::optional<double> view_angle_deg, const common::ObservationTime &time,
      const ColorProbe &color_probe)
  {
    if (!time.observed_valid())
    {
      // 没有采集时刻 = 不知道这是哪一帧的数据。**绝不**拿处理时刻顶替：
      // 那会让事实永远显示"刚刚采集"，且无法与 TF / 动作后观测对齐。
      OperatorResult unknown = make_unknown(
          "O_top", "OBSERVED_TIME_INVALID", "缺少传感器采集时刻，只有处理时刻");
      unknown.stamp_s = time.processed_at_s;
      last_results_["tower_top:" + tower_id] = unknown;
      write_unknown(common::SlotGroup::TOWER, tower_id, time.processed_at_s,
                    "OBSERVED_TIME_INVALID");
      return unknown;
    }
    const double now_s = time.processed_at_s;      // 只用于静止门限与龄期判断
    const double observed_s = time.observed_at_s;  // 写进事实的时刻

    // 在位塔顶观测：先要有该塔的结构事实（高度/位置），否则无从定位塔顶 ROI。
    const auto existing = towers_.find(tower_id);
    if (existing == towers_.end())
    {
      OperatorResult result = make_unknown(
          "O_top", "NO_TOWER_CONTEXT",
          "无该建塔处的结构事实：先请求 SLOT 再请求 TOWER_TOP");
      last_results_["tower_top:" + tower_id] = result;
      return result;
    }

    const double static_for = stationarity_.stationary_for(now_s);
    if (static_for < config_.static_before_measurement_s)
    {
      OperatorResult result = make_unknown(
          "O_top", "NOT_STATIC",
          "静止 " + format_fixed(static_for, 2) + "s < " +
              format_fixed(config_.static_before_measurement_s, 2) + "s");
      last_results_["tower_top:" + tower_id] = result;
      return result;
    }

    OperatorResult result = top_face_.analyze(points, view_angle_deg, color_probe, team_);
    result.stamp_s = observed_s;
    last_results_["tower_top:" + tower_id] = result;
    if (!result.ok())
    {
      // 顶面不可观测：只把 reason 记进诊断，不破坏已有结构事实。
      return result;
    }
    const common::UpFace up_face = result.payload.up_face.value_or(common::UpFace::UNKNOWN);
    common::TowerObservation &tower = existing->second;
    tower.top_face = up_face;
    tower.top_observed_at_s = observed_s;
    tower.top_face_team = common::usable_for_scoring(up_face)
                              ? common::up_face_color(up_face)
                              : common::TeamColor::UNKNOWN;
    tower.stamp_s = observed_s;

    common::SlotRecord record;
    record.group = common::to_string(common::SlotGroup::TOWER);
    record.slot_id = tower_id;
    record.state = common::to_string(tower.state);
    record.confidence = tower.confidence;
    record.stamp_s = observed_s;
    record.source_level = tower.source_level;
    record.ttl_s = ttl("tower");
    record.detail = "O_top;up_face=" + common::to_string(up_face) + ";top_face_team=" +
                    common::to_string(tower.top_face_team);
    world_.update(record);
    return result;
  }

  std::optional<common::TowerObservation> VisionPipeline::tower(
      const std::string &tower_id) const
  {
    const auto existing = towers_.find(tower_id);
    if (existing == towers_.end())
    {
      return std::nullopt;
    }
    return existing->second;
  }

  OperatorResult VisionPipeline::observe_hole(
      const std::string &pedestal_id, const std::vector<common::Vec3> &rim_points,
      std::optional<double> view_angle_deg, const common::ObservationTime &time)
  {
    if (!time.observed_valid())
    {
      // 没有采集时刻 = 不知道这是哪一帧的数据。**绝不**拿处理时刻顶替：
      // 那会让事实永远显示"刚刚采集"，且无法与 TF / 动作后观测对齐。
      OperatorResult unknown = make_unknown(
          "O_hole", "OBSERVED_TIME_INVALID", "缺少传感器采集时刻，只有处理时刻");
      unknown.stamp_s = time.processed_at_s;
      last_results_["pedestal:" + pedestal_id] = unknown;
      write_unknown(common::SlotGroup::PEDESTAL, pedestal_id, time.processed_at_s,
                    "OBSERVED_TIME_INVALID");
      return unknown;
    }
    const double now_s = time.processed_at_s;      // 只用于静止门限与龄期判断
    const double observed_s = time.observed_at_s;  // 写进事实的时刻
    const OperatorResult result = hole_.fit(rim_points, view_angle_deg);
    record_pedestal(pedestal_id, result, time, false);
    return result;
  }

  OperatorResult VisionPipeline::observe_ball_placed(
      const std::string &pedestal_id, const std::vector<common::Vec3> &surface_points,
      const common::ObservationTime &time, const std::optional<OperatorResult> &hole_result)
  {
    if (!time.observed_valid())
    {
      // 没有采集时刻 = 不知道这是哪一帧的数据。**绝不**拿处理时刻顶替：
      // 那会让事实永远显示"刚刚采集"，且无法与 TF / 动作后观测对齐。
      OperatorResult unknown = make_unknown(
          "O_ball", "OBSERVED_TIME_INVALID", "缺少传感器采集时刻，只有处理时刻");
      unknown.stamp_s = time.processed_at_s;
      last_results_["pedestal:" + pedestal_id] = unknown;
      write_unknown(common::SlotGroup::PEDESTAL, pedestal_id, time.processed_at_s,
                    "OBSERVED_TIME_INVALID");
      return unknown;
    }
    const double observed_s = time.observed_at_s;  // 写进事实的时刻
    OperatorResult result = ball_.fit(surface_points);
    // 分级起点：见球（BALL_SEEN）。有新鲜座孔参考时再升级为 OVER_SOCKET / STABLE_SEATED。
    if (result.ok())
    {
      result.payload.stone_state = "BALL_SEEN";
    }
    // 孔位事实必须**先于**本次球的观测、且在 TTL 内。旧的 hole 缓存不能因为又来了
    // 一次球扫描就自动变成新鲜参考：球一旦移动过，旧孔心与当前球心的偏差毫无意义，
    // 硬算出来的 seated 就是编的。
    bool hole_usable = result.ok() && hole_result.has_value() && hole_result->ok();
    if (hole_usable)
    {
      const double hole_age_s = observed_s - hole_result->stamp_s;
      const bool hole_stamp_ok = std::isfinite(hole_result->stamp_s) && hole_result->stamp_s > 0.0;
      if (!hole_stamp_ok || hole_age_s < -0.05 || hole_age_s > ttl("pedestal"))
      {
        hole_usable = false;
        result.payload.seated.reset();
        result.payload.hole_offset_m.reset();
        result.payload.note = "HOLE_FACT_STALE";
      }
    }
    if (hole_usable)
    {
      // 3.6.4 的视觉判据：球心与孔心的水平偏差必须落在"座口外沿 − 孔口"的一半余量内。
      // 球半径 0.105 > 孔半径 0.090，球不会穿过孔、只会坐在孔口；一旦水平偏差超过
      // 外沿-孔口（45 mm）的一半，球就落到 180-270 的环面上，那里是中性平衡 -> 会滚走。
      const common::Vec3 ball_center = result.payload.center.value_or(common::Vec3{});
      const common::Vec3 hole_center = hole_result->payload.center.value_or(common::Vec3{});
      const common::Vec3 offset = ball_center - hole_center;
      const double horizontal = common::Vec3{offset.x, offset.y, 0.0}.norm();
      const double allowance =
          common::rules::FIELD.central_base_rim_annulus_outer_radius_m() -
          common::rules::FIELD.central_base_hole_radius_m();
      result.payload.hole_offset_m = horizontal;
      result.payload.seated = horizontal <= allowance * 0.5;
      // 分级升级：有新鲜座孔参考 -> BALL_OVER_SOCKET；落座 -> BALL_STABLE_SEATED。
      // RELEASE_CONFIRMED（夹爪已松开）视觉无法观测，恒为 UNKNOWN，不在视觉层造假。
      result.payload.stone_state =
          result.payload.seated.value_or(false) ? "BALL_STABLE_SEATED" : "BALL_OVER_SOCKET";
    }
    record_pedestal(pedestal_id, result, time, true);
    return result;
  }

  OperatorResult VisionPipeline::observe_logo(
      const std::string &logo_name, const std::optional<common::Pose3> &pose,
      std::optional<double> score, std::optional<double> observation_age_ms, double now_s)
  {
    OperatorResult result = logo_.validate(logo_name, pose, score, observation_age_ms);
    result.stamp_s = now_s;
    last_results_["logo:" + logo_name] = result;
    if (result.ok())
    {
      common::SlotRecord record;
      record.group = common::to_string(common::SlotGroup::ROBOT_POSE);
      record.slot_id = logo_name;
      record.state = "PRESENT";
      record.confidence = result.confidence();
      record.stamp_s = now_s;
      record.source_level = result.source_level();
      record.ttl_s = ttl("robot_pose");
      record.detail = "logo_score=" + format_fixed(score.value_or(0.0), 3) +
                      ",age=" + format_fixed(observation_age_ms.value_or(0.0), 1) + "ms";
      world_.update(record);
    }
    else
    {
      write_unknown(
          common::SlotGroup::ROBOT_POSE, logo_name, now_s,
          result.reason.has_value() ? result.reason->code : "LOGO_FAILED", ttl("robot_pose"));
    }
    return result;
  }
  common::TruthValue VisionPipeline::verify_prediction(
      const std::string &slot_id, double now_s, const std::string &expected_state,
      const std::vector<double> &expected_delta_z_m, const std::optional<OperatorResult> &observed,
      double dz_tolerance_m, double required_after_s)
  {
    // 缺陷 A1：**不再回退到 last_results_**。缓存里的结果没有可靠观测时刻，
    // 拿它"验证"等于允许"动作前的成功"证明"动作后也成功"——这是闭环里最坏的一种假通过。
    // 现在只有两条路能走到后面的比对：调用方显式给出观测，且该观测晚于动作完成时刻。
    if (!observed.has_value())
    {
      common::VisionEvent event;
      event.code = common::EventCode::POST_OBSERVATION_MISSING;
      event.stamp_s = now_s;
      event.source_id = slot_id;
      event.confidence = 1.0;
      event.detail = "动作后没有取得新观测：必须重新扫描，不能据此判定成功或失败";
      pending_events_.push_back(event);
      return common::TruthValue::UNKNOWN;
    }
    if (!(observed->stamp_s > required_after_s))
    {
      common::VisionEvent event;
      event.code = common::EventCode::POST_OBSERVATION_STALE;
      event.stamp_s = now_s;
      event.source_id = slot_id;
      event.confidence = 1.0;
      event.detail = "动作后观测不够新：observed_stamp=" +
        format_fixed(observed->stamp_s, 3) + " required_after=" +
        format_fixed(required_after_s, 3) +
        "（0.000 表示该结果未标注观测时刻，不得作为动作后证据）";
      pending_events_.push_back(event);
      return common::TruthValue::UNKNOWN;
    }
    if (observed->truth == common::TruthValue::UNKNOWN)
    {
      common::VisionEvent event;
      event.code = common::EventCode::LOW_CONFIDENCE;
      event.stamp_s = now_s;
      event.source_id = slot_id;
      event.confidence = 1.0;
      event.detail = "动作后观测不可用：需要重测，不能据此判定失败";
      pending_events_.push_back(event);
      return common::TruthValue::UNKNOWN;
    }
    const OperatorResult *result = &(*observed);
    const std::string actual_state = result->payload.state_label();
    const std::vector<double> &actual_deltas = result->payload.delta_z_m;
    bool mismatch = actual_state != expected_state;
    std::string detail = "expected=" + expected_state + ";actual=" + actual_state;
    if (!expected_delta_z_m.empty())
    {
      if (actual_deltas.size() != expected_delta_z_m.size())
      {
        mismatch = true;
        detail += ";dz_count expected " + std::to_string(expected_delta_z_m.size()) + " actual " +
                  std::to_string(actual_deltas.size());
      }
      else
      {
        bool deltas_ok = true;
        for (std::size_t index = 0; index < actual_deltas.size(); ++index)
        {
          if (!(std::fabs(actual_deltas[index] - expected_delta_z_m[index]) <= dz_tolerance_m))
          {
            deltas_ok = false;
            break;
          }
        }
        mismatch = mismatch || !deltas_ok;
        detail += ";dz_expected=" + [&expected_delta_z_m]()
        {
          std::string text = "(";
          for (std::size_t index = 0; index < expected_delta_z_m.size(); ++index)
          {
            text += (index == 0 ? "" : ", ") + format_fixed(expected_delta_z_m[index], 4);
          }
          return text + ")";
        }();
        detail += ";dz_actual=" + [&actual_deltas]()
        {
          std::string text = "(";
          for (std::size_t index = 0; index < actual_deltas.size(); ++index)
          {
            text += (index == 0 ? "" : ", ") + format_fixed(actual_deltas[index], 4);
          }
          return text + ")";
        }();
      }
    }

    if (mismatch)
    {
      common::VisionEvent event;
      event.code = common::EventCode::PREDICTION_MISMATCH;
      event.stamp_s = now_s;
      event.source_id = slot_id;
      event.confidence = result->confidence();
      event.detail = detail;
      pending_events_.push_back(event);
      return common::TruthValue::FALSE;
    }
    return common::TruthValue::TRUE;
  }

  common::PerceptionSnapshot VisionPipeline::snapshot(double now_s)
  {
    // V3 3.6.2：每个节拍用当前可信证据更新保护法则锁存（资格一经合法达成永久有效）。
    observe_protection(now_s);

    std::vector<common::PieceObservation> pieces;
    pieces.reserve(pieces_.size());
    for (const auto &entry : pieces_)
    {
      pieces.push_back(apply_age_gate(entry.second, now_s));
    }
    std::vector<common::TowerObservation> towers;
    towers.reserve(towers_.size());
    for (const auto &entry : towers_)
    {
      // 缺陷 A3：塔结构也必须过龄期门控，不能因为"塔比较持久"就跳过。
      towers.push_back(apply_tower_age_gate(entry.second, now_s));
    }

    std::vector<common::VisionEvent> derived = events_.derive(now_s, towers, pieces, team_, world_);
    derived.insert(derived.end(), pending_events_.begin(), pending_events_.end());
    pending_events_.clear();

    common::PerceptionSnapshot snapshot;
    snapshot.stamp_s = now_s;
    snapshot.pieces = pieces;
    snapshot.towers = towers;
    snapshot.events = derived;
    snapshot.world = world_.snapshot(now_s);
    snapshot.diagnostics.push_back("team=" + common::to_string(team_));
    snapshot.diagnostics.push_back("world_slots=" + std::to_string(world_.size()));
    snapshot.diagnostics.push_back(
        "static_for=" + format_fixed(stationarity_.stationary_for(now_s), 2) + "s");
    snapshot.diagnostics.push_back("pieces=" + std::to_string(pieces.size()));
    snapshot.diagnostics.push_back("towers=" + std::to_string(towers.size()));
    // 这条诊断是写给读者看的：map 系坐标只允许用于"走近"，不允许用于叠层。
    snapshot.diagnostics.push_back("map=coarse-navigation-only");
    return snapshot;
  }

  common::PieceObservation VisionPipeline::apply_age_gate(
      const common::PieceObservation &observation, double now_s) const
  {
    // 未来时间戳不得冒充"刚刚观测"（负龄期在旧实现里无条件通过）。
    if (classify_observation_time(observation.stamp_s, now_s, config_.pose_max_age_s) ==
      TimeVerdict::FRESH)
    {
      return observation;
    }
    // 降级：置信度 0 + L3_PRIOR。graspable() 因此变 false，
    // 消费方**不需要**自己写"检查年龄"——不变量落在数据上。
    common::PieceObservation degraded = observation;
    degraded.confidence = 0.0;
    degraded.source_level = common::SourceLevel::L3_PRIOR;
    return degraded;
  }

  common::TowerObservation VisionPipeline::apply_tower_age_gate(
      const common::TowerObservation &observation, double now_s) const
  {
    // P0-1：塔的可信度由**最旧的必要子事实**决定，而不是"最近一次任何刷新"。
    // 分事实时刻未标注（0.0）时回退到聚合 stamp_s，兼容直接构造的观测。
    double oldest_at = observation.structure_observed_at_s > 0.0
      ? observation.structure_observed_at_s
      : observation.stamp_s;
    if (observation.stamp_s > 0.0)
    {
      oldest_at = std::min(oldest_at, observation.stamp_s);
    }
    if (observation.top_observed_at_s > 0.0)
    {
      oldest_at = std::min(oldest_at, observation.top_observed_at_s);
    }
    if (observation.alignment_observed_at_s > 0.0)
    {
      oldest_at = std::min(oldest_at, observation.alignment_observed_at_s);
    }
    // 与 pieces 用同一个判据：塔的最旧必要子事实来自"未来"同样是不可用。
    if (classify_observation_time(oldest_at, now_s, config_.pose_max_age_s) ==
      TimeVerdict::FRESH)
    {
      return observation;
    }
    // 与 apply_age_gate 同款处理：置信度 0 + L3_PRIOR，stamp_s 保留原观测时刻。
    // 消费方**不需要**自己写"检查年龄"——不变量落在数据上。
    common::TowerObservation degraded = observation;
    degraded.confidence = 0.0;
    degraded.source_level = common::SourceLevel::L3_PRIOR;
    return degraded;
  }

  void VisionPipeline::record_pedestal(
      const std::string &pedestal_id, const OperatorResult &result,
      const common::ObservationTime &time, bool with_stone)
  {
    // 事实时刻用**采集**时刻；处理时刻只用来做龄期判断。
    const double observed_s = time.observed_at_s;
    const double now_s = time.processed_at_s;
    OperatorResult stamped = result;
    stamped.stamp_s = observed_s;
    last_results_["pedestal:" + pedestal_id] = stamped;
    if (result.ok())
    {
      common::SlotRecord record;
      record.group = common::to_string(common::SlotGroup::PEDESTAL);
      record.slot_id = pedestal_id;
      record.state = with_stone ? "PRESENT_STONE" : "PRESENT";
      record.confidence = result.confidence();
      record.stamp_s = observed_s;
      record.source_level = result.source_level();
      record.ttl_s = ttl("pedestal");
      record.detail = result.operator_name;
      // 五色石落座分级带进世界状态 detail，行为层可读、可审计（BALL_SEEN /
      // BALL_OVER_SOCKET / BALL_STABLE_SEATED；RELEASE_CONFIRMED 恒 UNKNOWN）。
      if (with_stone && !result.payload.stone_state.empty())
      {
        record.detail += ":" + result.payload.stone_state;
      }
      world_.update(record);
    }
    else
    {
      write_unknown(
          common::SlotGroup::PEDESTAL, pedestal_id, now_s,
          result.reason.has_value() ? result.reason->code : "FIT_REJECTED");
    }
  }

  void VisionPipeline::write_unknown(
      const std::string &group, const std::string &slot_id, double now_s, const std::string &detail,
      std::optional<double> ttl_override)
  {
    common::SlotRecord record;
    record.group = group;
    record.slot_id = slot_id;
    record.state = "UNKNOWN";
    record.confidence = 0.0;
    record.stamp_s = now_s;
    // **同时**把来源等级降到 L3：只把 state 改成 UNKNOWN 而保留 L0，
    // 会让消费者误以为仍可用。
    record.source_level = common::SourceLevel::L3_PRIOR;
    record.ttl_s = ttl_override.has_value() ? *ttl_override : ttl(group);
    record.detail = detail;
    world_.update(record);
  }

  void VisionPipeline::write_unknown(
      common::SlotGroup group, const std::string &slot_id, double now_s, const std::string &detail,
      std::optional<double> ttl_override)
  {
    write_unknown(common::to_string(group), slot_id, now_s, detail, ttl_override);
  }

  ProtectionEvidence VisionPipeline::evaluate_current_protection(double now_s) const
  {
    ProtectionEvidence evidence;
    std::vector<std::string> qualified_ids;
    for (const auto &entry : towers_)
    {
      // P1/9.2：塔事实必须过龄期门控，不能用过期塔凑满两座（V3 3.6.1 要求"同时"
      // 在一个可信观察窗口内成立）。apply_tower_age_gate 把过期塔降级为 L3_PRIOR
      // + confidence=0；L3_PRIOR 也代表"仅先验、未验证"，同样不能算 currently_confirmed。
      const common::TowerObservation observation = apply_tower_age_gate(entry.second, now_s);
      if (observation.state != common::TowerState::COMPLETE)
      {
        continue;
      }
      if (observation.source_level == common::SourceLevel::L3_PRIOR)
      {
        continue;
      }
      if (common::up_face_color(observation.top_face) != team_)
      {
        // 3.5.6/3.5.7：全塔归属由**顶面颜色**决定。顶面不是本队色（或半红半蓝）
        // 就不算本队全塔，也就不能在 3.6.1 里计数。
        continue;
      }
      ++evidence.own_count;
      if (observation.slot.is_public_build_zone())
      {
        ++evidence.public_count;
      }
      qualified_ids.push_back(entry.first);
    }
    const common::rules::ProtectionSpec &requirement = common::rules::PROTECTION;
    evidence.currently_confirmed =
        evidence.own_count >= requirement.towers_required &&
        evidence.public_count >= requirement.public_required;
    if (evidence.currently_confirmed)
    {
      evidence.proof.valid = true;
      evidence.proof.qualified_at_s = now_s;
      evidence.proof.own_count = evidence.own_count;
      evidence.proof.public_count = evidence.public_count;
      std::string ids;
      for (std::size_t i = 0; i < qualified_ids.size(); ++i)
      {
        if (i > 0U)
        {
          ids += ",";
        }
        ids += qualified_ids[i];
      }
      evidence.proof.tower_ids = ids;
    }
    return evidence;
  }

  std::tuple<bool, int, int> VisionPipeline::protected_towers(double now_s) const
  {
    const ProtectionEvidence evidence = evaluate_current_protection(now_s);
    return {evidence.currently_confirmed, evidence.own_count, evidence.public_count};
  }

  void VisionPipeline::observe_protection(double now_s)
  {
    // 只有"当前可信满足"才喂进锁存；锁存一旦成立，之后不再回退（V3 3.6.2 永久有效）。
    protection_history_.observe(evaluate_current_protection(now_s));
  }

  bool VisionPipeline::protection_qualified() const
  {
    return protection_history_.ever_legally_qualified();
  }

  const ProtectionProof & VisionPipeline::protection_proof() const
  {
    return protection_history_.first_proof();
  }

  void VisionPipeline::reset_protection()
  {
    protection_history_.reset();
  }

  common::SlotRecord VisionPipeline::slot_record(
      common::SlotGroup group, const std::string &slot_id, double now_s) const
  {
    return world_.get(group, slot_id, now_s);
  }

  common::SlotRecord VisionPipeline::slot_record(
      const std::string &group, const std::string &slot_id, double now_s) const
  {
    return world_.get(group, slot_id, now_s);
  }

  std::optional<OperatorResult> VisionPipeline::last_result(const std::string &key) const
  {
    const auto entry = last_results_.find(key);
    if (entry == last_results_.end())
    {
      return std::nullopt;
    }
    return entry->second;
  }
} // namespace nvwa::perception

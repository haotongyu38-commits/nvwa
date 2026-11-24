// 感知编排器：从"一次观测"到"一帧事实"。
//
// 这一层是唯一持有状态的感知代码。它负责：
//
// 1. **强制 I1（观测即静止）**：用于操作的位姿只能来自机器人静止 ≥300 ms 的观测。
//    静止时长由本模块自己从底盘位姿量出来，**不接受调用方自报**。
// 2. **强制 I2（相对优先 + 龄期）**：超过 pose_max_age_s 的事实降级为 L3 且置信度归零，
//    让"追一个过期目标"在类型层面就不可能。
// 3. **维护世界状态表**：每个算子结果落到对应槽位，带 TTL。
// 4. **I5（预测-观测一致）**：动作后比对预期与实测，只产出事实事件，
//    由决策层决定怎么处理。
// 5. **产出快照**：PerceptionSnapshot，四个话题（blocks/towers/world_state/events）
//    都从这里出。
//
// 刻意不做的事
// -----------
// * 不选目标、不排顺序、不发动作 —— 那是行为树。
// * 不做坐标变换之外的"物理推理" —— 全部判据在算子层，本层只做门控与记账。
#pragma once

#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "nvwa_facts/color.hpp"
#include "nvwa_facts/config.hpp"
#include "nvwa_facts/contracts.hpp"
#include "nvwa_facts/observation_time.hpp"
#include "nvwa_facts/tf.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_facts/world_state.hpp"
#include "nvwa_br_perception_core/events.hpp"
#include "nvwa_br_perception_core/operators.hpp"
#include "nvwa_br_perception_core/tracking.hpp"
#include "nvwa_br_perception_core/transfer.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

// ---------------------------------------------------------------------------
// I1 的实现：静止检测器
// ---------------------------------------------------------------------------
class StationarityMonitor
{
public:
  explicit StationarityMonitor(
    double required_s = 0.30, double linear_tolerance_m = 0.010,
    double angular_tolerance_rad = 0.0175);

  void update(const common::Pose3 & pose, double stamp_s);

  double stationary_for(double now_s) const;

  bool is_stationary(std::optional<double> now_s = std::nullopt) const;

  double required_s() const;
  double linear_tolerance_m() const;
  double angular_tolerance_rad() const;

  void reset();

private:
  double required_s_;
  double linear_tolerance_m_;
  double angular_tolerance_rad_;
  std::optional<common::Pose3> last_pose_;
  double last_stamp_ = 0.0;
  std::optional<double> still_since_;
};

// ---------------------------------------------------------------------------
// 编排器
// ---------------------------------------------------------------------------
enum class TimeVerdict : std::uint8_t {
  FRESH = 0,
  STALE = 1,
  FUTURE_SKEW = 2,
  MISSING = 3,
};

constexpr double kObservationFutureToleranceS =
  nvwa::facts::kObservationFutureToleranceS;

inline TimeVerdict classify_observation_time(
  double observed_s, double now_s, double max_age_s)
{
  if (!std::isfinite(observed_s) || !std::isfinite(now_s) || !std::isfinite(max_age_s) ||
    max_age_s <= 0.0)
  {
    return TimeVerdict::MISSING;
  }
  const double age = now_s - observed_s;
  if (age < -kObservationFutureToleranceS) {
    return TimeVerdict::FUTURE_SKEW;
  }
  if (age > max_age_s) {
    return TimeVerdict::STALE;
  }
  return TimeVerdict::FRESH;
}

// ---------------------------------------------------------------------------
// V3 3.6.2 保护法则：区分「当前可信满足」与「曾合法达成资格」。
//
// currently_confirmed 只回答"此刻两座本队全塔（其中至少一座公共/L2）在一个可信
// 观察窗口内成立"；ever_legally_qualified 回答"资格是否曾在比赛期间合法达成"，
// 一旦达成永久有效，不能因之后观测断流/塔遭对方改变而回退。
// ---------------------------------------------------------------------------
struct ProtectionProof {
  bool valid = false;
  double qualified_at_s = 0.0;  // 首次达成时刻
  std::string tower_ids;        // 达成资格的两座塔 ID（逗号分隔，审计用）
  int own_count = 0;
  int public_count = 0;
};

struct ProtectionEvidence {
  bool currently_confirmed = false;
  int own_count = 0;
  int public_count = 0;
  ProtectionProof proof;
};

class ProtectionHistory
{
public:
  bool ever_legally_qualified() const { return ever_legally_qualified_; }
  const ProtectionProof & first_proof() const { return first_proof_; }

  // 仅当"当前可信满足"首次成立时锁存；之后不再变（V3 3.6.2 永久有效）。
  void observe(const ProtectionEvidence & evidence)
  {
    if (evidence.currently_confirmed && !ever_legally_qualified_) {
      ever_legally_qualified_ = true;
      first_proof_ = evidence.proof;
    }
  }

  // 比赛重新开始/重试：按规则区分，需要显式重置，不靠掉帧触发。
  void reset()
  {
    ever_legally_qualified_ = false;
    first_proof_ = ProtectionProof{};
  }

private:
  bool ever_legally_qualified_ = false;
  ProtectionProof first_proof_;
};

class VisionPipeline
{
public:
  explicit VisionPipeline(
    const common::config::VisionConfig & config, common::TeamColor team = common::TeamColor::RED);

  const common::config::VisionConfig & config() const;
  common::TeamColor team() const;

  // ---- 内部件的只读/可写访问（ROS 适配层与单测都要用） ----
  const common::color::ChromaticityColorModel & color() const;
  const BoxOperator & box() const;
  const TopFaceOperator & top_face() const;
  const SlotOperator & slot() const;
  const HoleOperator & hole() const;
  const BallOperator & ball() const;
  const LogoOperator & logo() const;
  const TransferOperator & transfer() const;
  const PieceTracker & tracker() const;
  const EventDeriver & events() const;
  const StationarityMonitor & stationarity() const;
  const common::WorldStateTable & world() const;
  common::WorldStateTable & mutable_world();
  const common::tf::FrameGraph & frames() const;

  // ==================================================================
  // 输入侧
  // ==================================================================
  void update_base_pose(const common::Pose3 & pose, double stamp_s);

  std::pair<std::vector<common::PieceObservation>, std::vector<OperatorResult>> observe_transfer(
    const std::vector<PieceCandidate> & candidates, double now_s);

  void observe_empty(
    common::SlotGroup group, const std::string & slot_id, double now_s, double confidence,
    common::SourceLevel source_level = common::SourceLevel::L1_2D_DEPTH);
  void observe_empty(
    const std::string & group, const std::string & slot_id, double now_s, double confidence,
    common::SourceLevel source_level = common::SourceLevel::L1_2D_DEPTH);

  OperatorResult observe_tower(
    const std::string & tower_id, const std::vector<common::Vec3> & points,
    std::optional<double> view_angle_deg, double now_s,
    common::UpFace top_face = common::UpFace::UNKNOWN,
    std::optional<double> base_z_m = std::nullopt,
    std::optional<common::Vec3> zone_center_xy = std::nullopt);

  // 时间用 ObservationTime 传：观测时刻、接收时刻、处理时刻是三个不同的东西，
  // 处理时刻**不许**冒充观测时刻写进事实（R3.2）。
  OperatorResult observe_top_face(
    const std::string & slot_id, const std::vector<common::Vec3> & points,
    std::optional<double> view_angle_deg, const common::ObservationTime & time,
    const ColorProbe & color_probe = ColorProbe{});

  OperatorResult observe_tower_top_face(
    const std::string & tower_id, const std::vector<common::Vec3> & points,
    std::optional<double> view_angle_deg, const common::ObservationTime & time,
    const ColorProbe & color_probe = ColorProbe{});

  std::optional<common::TowerObservation> tower(const std::string & tower_id) const;

  bool update_tower_alignment(const common::TowerAlignmentSnapshot & snapshot);

  std::optional<common::TowerAlignmentSnapshot> tower_alignment(
    const std::string & tower_id) const;

  void invalidate_tower_alignment(const std::string & tower_id, const std::string & reason);

  OperatorResult observe_hole(
    const std::string & pedestal_id, const std::vector<common::Vec3> & rim_points,
    std::optional<double> view_angle_deg, const common::ObservationTime & time);

  OperatorResult observe_ball_placed(
    const std::string & pedestal_id, const std::vector<common::Vec3> & surface_points,
    const common::ObservationTime & time,
    const std::optional<OperatorResult> & hole_result = std::nullopt);

  OperatorResult observe_logo(
    const std::string & logo_name, const std::optional<common::Pose3> & pose,
    std::optional<double> score, std::optional<double> observation_age_ms, double now_s);

  // ==================================================================
  // I5：预测-观测一致
  // ==================================================================
  common::TruthValue verify_prediction(
    const std::string & slot_id, double now_s, const std::string & expected_state,
    const std::vector<double> & expected_delta_z_m = {},
    const std::optional<OperatorResult> & observed = std::nullopt, double dz_tolerance_m = 0.010,
    double required_after_s = std::numeric_limits<double>::infinity());

  // ==================================================================
  // 输出侧
  // ==================================================================
  common::PerceptionSnapshot snapshot(double now_s);

  common::TowerObservation apply_tower_age_gate(
    const common::TowerObservation & observation, double now_s) const;

  std::tuple<bool, int, int> protected_towers(double now_s) const;

  // V3 3.6.2：更新保护法则锁存（在 snapshot() 里按节拍调用），
  // 用当前可信证据喂 ProtectionHistory。资格一旦合法达成即永久有效。
  void observe_protection(double now_s);
  bool protection_qualified() const;
  const ProtectionProof & protection_proof() const;
  // 比赛重新开始/重试时显式重置；不靠掉帧触发（V3 3.6.2 区分历史资格与当前观测）。
  void reset_protection();

  common::SlotRecord slot_record(
    common::SlotGroup group, const std::string & slot_id, double now_s) const;
  common::SlotRecord slot_record(
    const std::string & group, const std::string & slot_id, double now_s) const;

  std::optional<OperatorResult> last_result(const std::string & key) const;

private:
  void register_slots();
  double ttl(const std::string & group) const;
  void write_unknown(
    const std::string & group, const std::string & slot_id, double now_s,
    const std::string & detail, std::optional<double> ttl_override = std::nullopt);
  void write_unknown(
    common::SlotGroup group, const std::string & slot_id, double now_s,
    const std::string & detail, std::optional<double> ttl_override = std::nullopt);
  void record_pedestal(
    const std::string & pedestal_id, const OperatorResult & result,
    const common::ObservationTime & time, bool with_stone);
  common::PieceObservation apply_age_gate(
    const common::PieceObservation & observation, double now_s) const;
  ProtectionEvidence evaluate_current_protection(double now_s) const;

  common::config::VisionConfig config_;
  common::TeamColor team_;
  common::WorldStateTable world_;
  common::color::ChromaticityColorModel color_;
  BoxOperator box_;
  TopFaceOperator top_face_;
  SlotOperator slot_;
  HoleOperator hole_;
  BallOperator ball_;
  LogoOperator logo_;
  TransferOperator transfer_;
  PieceTracker tracker_;
  EventDeriver events_;
  StationarityMonitor stationarity_;

  std::map<std::string, common::PieceObservation> pieces_;
  std::map<std::string, common::TowerObservation> towers_;
  std::map<std::string, common::TowerAlignmentSnapshot> tower_alignments_;
  std::map<std::string, OperatorResult> last_results_;
  std::vector<common::VisionEvent> pending_events_;
  common::tf::FrameGraph frames_;
  ProtectionHistory protection_history_;
};
}  // namespace nvwa::perception

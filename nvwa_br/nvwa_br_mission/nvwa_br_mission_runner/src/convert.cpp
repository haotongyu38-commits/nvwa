#include "nvwa_br_mission_runner/convert.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::mission
{
namespace
{
constexpr double kNsToS = 1e-9;
}  // namespace

double stamp_to_seconds(std::int32_t sec, std::uint32_t nanosec)
{
  // (0, 0) 是 ROS 里"时间未设置"的惯用值。**原样返回 0**，不兜底成"现在"：
  // 兜底会让"驱动没填 stamp"这件事彻底不可见，于是所有 TTL 判断都在用一个
  // 恰好等于收到时刻的假观测时刻，而它们看起来完全正常。
  if (sec == 0 && nanosec == 0U) {
    return 0.0;
  }
  return static_cast<double>(sec) + static_cast<double>(nanosec) * kNsToS;
}

FactStamp stamp_from_header(std::int32_t sec, std::uint32_t nanosec, double received_s)
{
  FactStamp stamp;
  stamp.observed_at_s = stamp_to_seconds(sec, nanosec);
  stamp.received_s = received_s;
  // observed_at_s == 0 表示消息没填。**这里不推导** —— 推导放在 ingest 里，
  // 只有一处，避免两处各推一次而语义不同。
  stamp.observed_is_derived = false;
  return stamp;
}

SourceLevel source_level_from_code(std::uint8_t code)
{
  switch (code) {
    case 0: return SourceLevel::L0_ROI_3D;
    case 1: return SourceLevel::L1_2D_DEPTH;
    case 2: return SourceLevel::L2_SINGLE_3D;
    case 3: return SourceLevel::L3_PRIOR;
    default:
      // 越界编码：取**最保守**的一级。
      // 猜成 L0（最高可信）会让一条来源不明的数据被允许用于精放。
      return SourceLevel::L3_PRIOR;
  }
}

float clamp_confidence(float value)
{
  // NaN 归 0（不置信），不是归 1。
  // 归 1 会让"置信度算崩了"表现成"非常确信"，这是最坏的一种失败。
  if (!std::isfinite(value)) {
    return 0.0F;
  }
  return std::clamp(value, 0.0F, 1.0F);
}

SlotFact to_slot_fact(const nvwa_interfaces::msg::SlotRecord & message, double received_s)
{
  SlotFact fact;
  fact.stamp = stamp_from_header(message.header.stamp.sec, message.header.stamp.nanosec,
                                 received_s);
  // `observed_at_s` 是**观测时刻**（不是写入时刻），比 header.stamp 更准，
  // 因此优先用它。为 0/非有限时才退回 header.stamp。
  if (std::isfinite(message.observed_at_s) && message.observed_at_s > 0.0) {
    fact.stamp.observed_at_s = message.observed_at_s;
  }
  fact.frame_id = message.header.frame_id;
  fact.group = message.group;
  fact.slot_id = message.slot_id;
  fact.state = message.state;
  fact.detail = message.detail;
  fact.confidence = clamp_confidence(message.confidence);
  fact.source_level = source_level_from_code(message.source_level);
  fact.ttl_s = std::isfinite(message.ttl_s) ? std::max(0.0, message.ttl_s) : 0.0;
  return fact;
}

std::vector<SlotFact> to_slot_facts(const nvwa_interfaces::msg::SlotRecordArray & message,
                                    double received_s)
{
  std::vector<SlotFact> facts;
  facts.reserve(message.items.size());
  for (const auto & item : message.items) {
    facts.push_back(to_slot_fact(item, received_s));
  }
  return facts;
}

TowerFact to_tower_fact(const nvwa_interfaces::msg::Tower & message, double received_s)
{
  TowerFact fact;
  fact.stamp = stamp_from_header(message.header.stamp.sec, message.header.stamp.nanosec,
                                 received_s);
  fact.frame_id = message.header.frame_id;
  fact.slot_id = message.slot_id;
  fact.level = message.level;
  fact.is_public_build_zone = message.is_public_build_zone;

  fact.state_code = message.state;
  fact.height_m = message.height_m;
  fact.top_edge_m = message.top_edge_m;
  fact.footprint_m = message.footprint_m;
  fact.verticality_deg = message.verticality_deg;
  fact.verticality_valid = message.verticality_valid;
  fact.top_face_code = message.top_face;
  fact.scoring_team_code = message.scoring_team;
  fact.layers = message.layers;
  fact.confidence = clamp_confidence(message.confidence);
  fact.source_level = source_level_from_code(message.source_level);

  fact.structurally_complete = message.structurally_complete;
  fact.alignment_verified = message.alignment_verified;
  fact.alignment_reason = message.alignment_reason;
  fact.alignment_precise = message.alignment_precise;
  fact.alignment_requires_edges = message.alignment_requires_edges;
  fact.alignment_pair_count = message.alignment_pair_count;
  fact.alignment_pair_verified = message.alignment_pair_verified;

  fact.foundation_team_code = message.foundation_team;
  fact.middle_team_code = message.middle_team;
  fact.top_face_team_code = message.top_face_team;

  // `state_name` 用塔状态枚举的**文本**。消息里只有 `uint8 state`，
  // 这里按 `nvwa_interfaces/Tower.msg` 注释里的编号表映射。
  // 不映射的话，日志里只能看到数字，现场没法读。
  switch (message.state) {
    case 0: fact.state_name = "UNKNOWN"; break;
    case 1: fact.state_name = "EMPTY"; break;
    case 2: fact.state_name = "FOUNDATION_PLACED"; break;
    case 3: fact.state_name = "STACK_READY"; break;
    case 4: fact.state_name = "COMPLETE"; break;
    case 5: fact.state_name = "WRONG_ORDER"; break;
    case 6: fact.state_name = "OCCUPIED_OR_INVALID"; break;
    case 7: fact.state_name = "LEANING"; break;
    default:
      // 未知编码：保留数字供排查，但名字留空 —— 名字留空会让任何
      // 按名字匹配的逻辑自然落到"不匹配"，而不是误匹配到某个已知状态。
      fact.state_name.clear();
      break;
  }
  return fact;
}

std::vector<TowerFact> to_tower_facts(const nvwa_interfaces::msg::TowerArray & message,
                                      double received_s)
{
  std::vector<TowerFact> facts;
  facts.reserve(message.items.size());
  for (const auto & item : message.items) {
    facts.push_back(to_tower_fact(item, received_s));
  }
  return facts;
}

nvwa::facts::SourceLevel alignment_source_level(
  bool valid, bool edge_alignment_valid, bool edge_evidence_conflict,
  double center_uncertainty_m)
{
  // `valid` 参与"是否够 L0"，但**不**降级到 L3：L3 的语义是"名义位置/过期/完全看不到"，
  // 而 valid=false 是"这次测量不成立"，两者不同。把 valid=false 压成 L3 会把
  // "测量失败"和"用先验顶替"混成一档，赛后无法区分。测量不成立由
  // AlignmentFact::alignment_truth 返回 UNKNOWN 表达（fact.cpp:248）。
  const bool complete = valid && edge_alignment_valid && !edge_evidence_conflict &&
    std::isfinite(center_uncertainty_m);
  return complete ? nvwa::facts::SourceLevel::L0_ROI_3D
                  : nvwa::facts::SourceLevel::L1_2D_DEPTH;
}

AlignmentFact to_alignment_fact(const nvwa_interfaces::msg::LayerAlignment & message,
                                double received_s)
{
  AlignmentFact fact;
  fact.stamp = stamp_from_header(message.header.stamp.sec, message.header.stamp.nanosec,
                                 received_s);
  fact.frame_id = message.header.frame_id;
  fact.tower_slot = message.tower_slot;
  fact.lower_id = message.lower_id;
  fact.upper_id = message.upper_id;

  fact.dx_m = message.dx_m;
  fact.dy_m = message.dy_m;
  fact.delta_yaw_rad = message.delta_yaw_rad;
  fact.tilt_deg = message.tilt_deg;
  fact.support_overlap_ratio = message.support_overlap_ratio;
  fact.max_extent_m = message.max_extent_m;

  fact.valid = message.valid;
  fact.confidence = clamp_confidence(message.confidence);
  fact.reason = message.reason;

  fact.edge_match_count = message.edge_match_count;
  fact.edge_max_error_m = message.edge_max_error_m;
  fact.edge_angle_error_deg = message.edge_angle_error_deg;
  fact.edge_alignment_valid = message.edge_alignment_valid;
  fact.edge_evidence_conflict = message.edge_evidence_conflict;
  fact.correction_x_m = message.correction_x_m;
  fact.correction_y_m = message.correction_y_m;

  // `center_uncertainty_m` 的 NaN 是**有意义的**（视觉侧约定：不可估计用 NaN，
  // 不用 0）。这里原样搬运，**不把 NaN 换成 0** —— 换成 0 等于宣布
  // "不确定度为零"，那是最危险的一种谎报。
  fact.center_uncertainty_m = message.center_uncertainty_m;

  // 对齐事实消息没有 source_level 字段，等级**由证据推导**（G1 定级）：
  // 完整几何证据才给 L0，否则 L1。旧实现一律给 L1，导致棱线齐全、
  // 不确定度已量化的对齐结论也只能当粗判 —— 与视觉侧的实际证据不符。
  fact.source_level = alignment_source_level(
    fact.valid, fact.edge_alignment_valid, fact.edge_evidence_conflict,
    fact.center_uncertainty_m);
  return fact;
}
}  // namespace nvwa::mission

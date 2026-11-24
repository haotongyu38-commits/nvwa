#include "nvwa_br_perception_core/events.hpp"

#include <cmath>
#include <cstdio>

namespace nvwa::perception
{
namespace
{
std::string format_deg(double value)
{
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.2f", value);
  return std::string(buffer);
}

std::string format_conf(double value)
{
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.2f", value);
  return std::string(buffer);
}

common::VisionEvent make_event(
  common::EventCode code, double now_s, const std::string & slot_id, double confidence,
  const std::string & detail)
{
  common::VisionEvent event;
  event.code = code;
  event.stamp_s = now_s;
  event.source_id = slot_id;
  event.confidence = confidence;
  event.detail = detail;
  return event;
}
}  // namespace

EventDeriver::EventDeriver(const common::config::EventConfig & config)
: config_(config)
{
}

const common::config::EventConfig & EventDeriver::config() const
{
  return config_;
}

std::vector<common::VisionEvent> EventDeriver::derive(
  double now_s, const std::vector<common::TowerObservation> & towers,
  const std::vector<common::PieceObservation> & transfers, common::TeamColor team,
  const common::WorldStateTable & world)
{
  std::vector<common::VisionEvent> events;
  const std::vector<common::VisionEvent> tower_derived = tower_events(now_s, towers, team);
  events.insert(events.end(), tower_derived.begin(), tower_derived.end());
  const std::vector<common::VisionEvent> transfer_derived =
    transfer_events(now_s, transfers, team, world);
  events.insert(events.end(), transfer_derived.begin(), transfer_derived.end());
  const std::vector<common::VisionEvent> pedestal_derived = pedestal_events(now_s, world);
  events.insert(events.end(), pedestal_derived.begin(), pedestal_derived.end());
  const std::vector<common::VisionEvent> low_derived =
    low_confidence_events(now_s, towers, transfers, world);
  events.insert(events.end(), low_derived.begin(), low_derived.end());
  return events;
}

std::vector<common::VisionEvent> EventDeriver::tower_events(
  double now_s, const std::vector<common::TowerObservation> & towers, common::TeamColor team)
{
  std::vector<common::VisionEvent> events;
  for (const common::TowerObservation & tower : towers) {
    const std::string & slot_id = tower.slot.id;
    const auto previous = last_tower_state_.find(slot_id);
    if (previous != last_tower_state_.end() && previous->second == tower.state) {
      continue;  // 电平未变化 -> 不发（边沿触发）
    }
    last_tower_state_[slot_id] = tower.state;

    switch (tower.state) {
      case common::TowerState::COMPLETE: {
        const common::TeamColor face_color = common::up_face_color(tower.top_face);
        events.push_back(make_event(
          common::EventCode::TOWER_OK, now_s, slot_id, tower.confidence,
          "三层完整；verticality=" + format_deg(tower.verticality_deg) + "°;top_face=" +
            common::to_string(tower.top_face) + ";matches_team=" +
            (face_color == team ? "True" : "False") + ";alignment=" +
            (tower.alignment_verified ? "VERIFIED" : tower.alignment_reason) +
            ";3.5.2/8.1.3"));
        // 3.5.6：顶面颜色不是本队色 -> 这座塔对本队不算"全塔"（影响保护法则 3.6.1）。
        if (common::usable_for_scoring(tower.top_face) && face_color != team) {
          events.push_back(make_event(
            common::EventCode::TOP_FACE_MISMATCH, now_s, slot_id, tower.confidence,
            "顶层顶面是 " + common::to_string(face_color) + "，本队 " + common::to_string(team) +
              "；按 3.5.6 该塔归对方"));
        }
        break;
      }
      case common::TowerState::WRONG_ORDER:
        // 8.1.6b：层序错的塔不得分，必须显式报警而不是当成功。
        events.push_back(make_event(
          common::EventCode::TOWER_WRONG_ORDER, now_s, slot_id, tower.confidence,
          "高度≈0.90 m 但顶层宽≈0.35 m：塔顶被放到了中间（违反 3.5.2）"));
        break;
      case common::TowerState::LEANING:
        // 层数对、但歪了：**不要**当成 COMPLETE。继续往上叠第三层会倒，
        // 而"倒塔"在 8.1.6 下直接丢整座塔的分。
        events.push_back(make_event(
          common::EventCode::TOWER_LEANING, now_s, slot_id, tower.confidence,
          "垂直度 " + format_deg(tower.verticality_deg) + "° 超过判据；建议先修正再继续叠层"));
        break;
      case common::TowerState::OCCUPIED_OR_INVALID:
        events.push_back(make_event(
          common::EventCode::SLOT_OCCUPIED, now_s, slot_id, tower.confidence,
          "塔位被占用或不符合建塔条件（3.5.1 投影超界 / 超层数 / 非比赛用品）"));
        break;
      case common::TowerState::FOUNDATION_PLACED:
      case common::TowerState::STACK_READY:
        events.push_back(make_event(
          common::EventCode::LAYER_OK, now_s, slot_id, tower.confidence,
          "state=" + common::to_string(tower.state) +
            ";layers=" + std::to_string(tower.layers.size())));
        break;
      case common::TowerState::EMPTY:
      case common::TowerState::UNKNOWN:
        // EMPTY 是"无需动作"，UNKNOWN 是"要重测"（由 LOW_CONFIDENCE 覆盖）-> 都不发事件。
        break;
    }
  }
  return events;
}

std::vector<common::VisionEvent> EventDeriver::transfer_events(
  double now_s, const std::vector<common::PieceObservation> & transfers, common::TeamColor team,
  const common::WorldStateTable & world)
{
  std::vector<common::VisionEvent> events;

  // ---- 逐件：塔顶朝上是什么面 ----
  for (const common::PieceObservation & piece : transfers) {
    if (piece.kind != common::PieceKind::TOP_200) {
      continue;
    }
    if (piece.up_face == common::UpFace::UNKNOWN) {
      continue;  // 看不清不报朝向，交给 LOW_CONFIDENCE
    }
    const auto previous = last_up_face_.find(piece.id);
    if (previous != last_up_face_.end() && previous->second == piece.up_face) {
      continue;
    }
    last_up_face_[piece.id] = piece.up_face;

    if (piece.up_face == common::UpFace::MIXED) {
      // 4.1.4 的默认状态；不是故障，是"需要翻转"（3.5.8 允许）。
      // 翻转方案是否有效由 flip_plan_valid / orientation_observable 另行表达：
      // 方向未知时 flip_required=true 但 flip_plan_valid=false，行为树必须重测。
      const bool plan_valid = piece.flip.has_value() && piece.flip->flip_plan_valid;
      events.push_back(make_event(
        common::EventCode::TOP_NEEDS_FLIP, now_s, piece.id, piece.confidence,
        "朝上是半红半蓝的侧面（术语 13 + 4.1.4）-> 需翻转 90°；翻转方案=" +
          std::string(plan_valid ? "VALID" : "UNKNOWN(先重测朝向)") +
          (piece.flip.has_value() && !piece.flip->orientation_observable
             ? "；orientation_observable=false"
             : "")));
    } else if (common::usable_for_scoring(piece.up_face) &&
               common::up_face_color(piece.up_face) != team)
    {
      events.push_back(make_event(
        common::EventCode::TOP_FACE_MISMATCH, now_s, piece.id, piece.confidence,
        "朝上纯色面是 " + common::to_string(common::up_face_color(piece.up_face)) + "，本队 " +
          common::to_string(team) + "：直放会把分给对方（3.5.6）"));
    }
  }

  // ---- 传递区整体：为空 / 无可用塔顶 ----
  // 只有表里**所有** transfer 槽位都是确定的 EMPTY 才敢说"空"；
  // 任何一个 UNKNOWN 都不能推出"TR 没送货"（UNKNOWN ≠ FALSE）。
  const std::map<std::string, std::string> states = world.states("transfer", now_s);
  if (states.empty()) {
    return events;
  }

  bool all_known = true;
  bool all_empty = true;
  for (const auto & entry : states) {
    if (entry.second == "UNKNOWN") {
      all_known = false;
    }
    if (entry.second != "EMPTY") {
      all_empty = false;
    }
  }
  const bool empty_now = all_known && all_empty;
  if (last_transfer_empty_ != std::optional<bool>(empty_now)) {
    last_transfer_empty_ = empty_now;
    if (empty_now) {
      events.push_back(make_event(
        common::EventCode::NO_PIECE_IN_TRANSFER, now_s, "transfer", 1.0,
        "传递区全部槽位确认空（3.4.5 交接点无货可接）"));
    }
  }

  // 只有"传递区确实被观测过"才谈得上"有没有可用塔顶"。
  // 否则开赛第一帧就会误报 NO_TOP_AVAILABLE（什么都还没看，不可能知道有没有）。
  if (!all_known) {
    return events;
  }
  bool has_usable_top = false;
  for (const common::PieceObservation & piece : transfers) {
    if (piece.kind != common::PieceKind::TOP_200) {
      continue;
    }
    if (piece.up_face == common::UpFace::PURE_RED || piece.up_face == common::UpFace::PURE_BLUE ||
        piece.up_face == common::UpFace::MIXED)
    {
      has_usable_top = true;
      break;
    }
  }
  if (last_transfer_top_available_ != std::optional<bool>(has_usable_top)) {
    last_transfer_top_available_ = has_usable_top;
    if (!has_usable_top) {
      events.push_back(make_event(
        common::EventCode::NO_TOP_AVAILABLE, now_s, "transfer", 1.0,
        "传递区内没有可用于封顶的塔顶（需 TR 继续送货，见 3.4.1/3.4.5）"));
    }
  }
  return events;
}

std::vector<common::VisionEvent> EventDeriver::pedestal_events(
  double now_s, const common::WorldStateTable & world)
{
  std::vector<common::VisionEvent> events;
  for (const common::SlotRecord & record : world.snapshot(now_s, "pedestal")) {
    const bool present = record.state == "PRESENT_STONE";
    const auto previous = last_pedestal_present_.find(record.slot_id);
    if (previous != last_pedestal_present_.end() && previous->second == present) {
      continue;
    }
    const bool had_previous = previous != last_pedestal_present_.end();
    const bool was_present = had_previous ? previous->second : false;
    last_pedestal_present_[record.slot_id] = present;
    // 只有"从'确认不在'变成'确认在'"才算落座。第一次看到就发 STONE_SEATED
    // 会让"重启节点"变成一次假的落座事件。
    if (present && had_previous && !was_present) {
      events.push_back(make_event(
        common::EventCode::STONE_SEATED, now_s, record.slot_id, record.confidence,
        "五色石已落在中央基座座孔内（3.6.4 最终目标）"));
    }
  }
  return events;
}

std::vector<common::VisionEvent> EventDeriver::low_confidence_events(
  double now_s, const std::vector<common::TowerObservation> & towers,
  const std::vector<common::PieceObservation> & transfers, const common::WorldStateTable & world)
{
  const double threshold = config_.low_confidence_threshold;
  const double repeat = config_.low_confidence_repeat_s;
  std::vector<common::VisionEvent> events;

  std::vector<std::pair<std::string, double>> candidates;
  candidates.reserve(towers.size() + transfers.size());
  for (const common::TowerObservation & tower : towers) {
    candidates.emplace_back(tower.slot.id, tower.confidence);
  }
  for (const common::PieceObservation & piece : transfers) {
    candidates.emplace_back(piece.id, piece.confidence);
  }
  // 外部事实（例如定位槽位或适配层写入的观测）不一定同时有 Tower/Piece 对象。
  // 只看上一层对象会让世界状态表里已明确标为低置信的事实永远不产生重测事件。
  // TTL 已过期和从未观测的 UNKNOWN 不算候选，避免启动时对每个预注册槽位刷屏。
  for (const common::SlotRecord & record : world.snapshot(now_s)) {
    if (record.state == "UNKNOWN" || record.source_level == common::SourceLevel::L3_PRIOR) {
      continue;
    }
    candidates.emplace_back(record.slot_id, record.confidence);
  }
  for (const auto & candidate : candidates) {
    if (candidate.second >= threshold) {
      continue;
    }
    const std::pair<std::string, std::string> key{
      common::to_string(common::EventCode::LOW_CONFIDENCE), candidate.first};
    const auto previous = last_emit_.find(key);
    // -1e9 表示"从未发过"：用一个大负数而不是 0，避免 now_s 很小时被误判成"刚发过"。
    const double last = previous == last_emit_.end() ? -1e9 : previous->second;
    if (now_s - last < repeat) {
      continue;
    }
    last_emit_[key] = now_s;
    events.push_back(make_event(
      common::EventCode::LOW_CONFIDENCE, now_s, candidate.first, candidate.second,
      "置信度 " + format_conf(candidate.second) + " < " + format_conf(threshold) +
        "：请换视角重测，不要直接使用"));
  }
  return events;
}
void EventDeriver::reset()
{
  last_tower_state_.clear();
  last_up_face_.clear();
  last_emit_.clear();
  last_pedestal_present_.clear();
  last_transfer_top_available_.reset();
  last_transfer_empty_.reset();
}

void EventDeriver::reset_slot(const std::string & slot_id)
{
  last_tower_state_.erase(slot_id);
  last_up_face_.erase(slot_id);
  last_pedestal_present_.erase(slot_id);
}
}  // namespace nvwa::perception

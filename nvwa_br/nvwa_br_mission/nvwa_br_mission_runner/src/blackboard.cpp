#include "nvwa_br_mission_runner/blackboard.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// Ingest
// ---------------------------------------------------------------------------
const char * to_string(Ingest result)
{
  switch (result) {
    case Ingest::ACCEPTED: return "ACCEPTED";
    case Ingest::REJECTED_OLDER: return "REJECTED_OLDER";
    case Ingest::REJECTED_DUPLICATE: return "REJECTED_DUPLICATE";
    case Ingest::ACCEPTED_BUT_UNUSABLE: return "ACCEPTED_BUT_UNUSABLE";
  }
  return "INGEST_UNKNOWN";
}

bool ingested(Ingest result)
{
  return result == Ingest::ACCEPTED || result == Ingest::ACCEPTED_BUT_UNUSABLE;
}

// ---------------------------------------------------------------------------
// StreamStatus
// ---------------------------------------------------------------------------
double StreamStatus::gap_s(double now_s) const
{
  if (!seen) {
    // 从未收到：返回 +inf 而不是 0。
    // 返回 0 会让"断流检测"在一条从没来过的 topic 上判定为健康 —— 这正是
    // 最危险的情况（相机没开，而所有检查都通过）。
    return std::numeric_limits<double>::infinity();
  }
  const double gap = now_s - last_received_s;
  // 时间回退时 gap 变负。夹 0 是乐观的，但断流检测用的是 `> max_gap`，
  // 负值同样不触发断流；真正的时钟问题由上层的 clock_jumps 暴露。
  return std::max(0.0, gap);
}

bool StreamStatus::stale(double now_s, double max_gap_s) const
{
  if (!seen) {
    return true;  // 从未收到 = 断流（"不知道"就是不知道）
  }
  return gap_s(now_s) > max_gap_s;
}

// ---------------------------------------------------------------------------
// ScanToken
// ---------------------------------------------------------------------------
bool ScanToken::acquire(const std::string & kind, const std::string & zone, double now_s,
                        double timeout_s)
{
  // 已有在途请求时**拒绝**新请求，而不是覆盖。
  //
  // 视觉节点自己就是单槽位的（后一个请求会静默覆盖前一个），如果任务层也覆盖，
  // 现象就是"我请求了但事实没更新"。宁可让第二次请求失败并暴露出来，
  // 也不要制造一个看不出来的黑洞。
  if (busy_ && !expired(now_s)) {
    return false;
  }
  busy_ = true;
  kind_ = kind;
  zone_ = zone;
  deadline_s_ = now_s + std::max(0.0, timeout_s);
  return true;
}

void ScanToken::release()
{
  busy_ = false;
  kind_.clear();
  zone_.clear();
  deadline_s_ = 0.0;
}

bool ScanToken::expired(double now_s) const { return busy_ && now_s >= deadline_s_; }

// ---------------------------------------------------------------------------
// TruthCounters
// ---------------------------------------------------------------------------
void Blackboard::TruthCounters::add(Truth value)
{
  switch (value) {
    case Truth::TRUE: ++true_count; break;
    case Truth::FALSE: ++false_count; break;
    case Truth::UNKNOWN: ++unknown; break;
  }
}

// ---------------------------------------------------------------------------
// Blackboard
// ---------------------------------------------------------------------------
Blackboard::Blackboard() = default;

Blackboard::Blackboard(Config config) : config_(std::move(config)) {}

// ---------------------------------------------------------------- 写入
Ingest Blackboard::ingest_slot(const SlotFact & fact, double now_s)
{
  ++world_state_stream_.total;
  world_state_stream_.seen = true;
  world_state_stream_.last_received_s = now_s;
  world_state_stream_.last_frame_id = fact.frame_id;

  const auto it = slots_.find(fact.slot_id);
  if (it != slots_.end()) {
    // R1：旧观测不覆盖新观测。
    if (!stamp_is_newer(fact.stamp, it->second.stamp)) {
      // 区分"更旧"与"完全同一时刻"：前者说明乱序，后者说明重复投递。
      // 现象不同（乱序要查队列深度，重复要查发布频率），所以码要分开。
      const bool duplicate =
        std::isfinite(fact.stamp.observed_at_s) &&
        std::isfinite(it->second.stamp.observed_at_s) &&
        std::fabs(fact.stamp.observed_at_s - it->second.stamp.observed_at_s) <= 1e-9;
      const Ingest result = duplicate ? Ingest::REJECTED_DUPLICATE : Ingest::REJECTED_OLDER;
      ++world_state_stream_.rejected;
      world_state_stream_.last_reject = result;
      return result;
    }
  }

  // 写入。即便事实本身不可用也写（调试要看得到最后一条是什么），
  // 但查询时会被门控成 UNKNOWN。
  const bool usable = fact.staleness_reason(now_s, config_.fact).empty();
  slots_[fact.slot_id] = fact;

  if (config_.verbose) {
    // P2 没有日志器；ROS 层会把 Ingest 结果打进日志。
  }
  return usable ? Ingest::ACCEPTED : Ingest::ACCEPTED_BUT_UNUSABLE;
}

Ingest Blackboard::ingest_tower(const TowerFact & fact, double now_s)
{
  ++tower_stream_.total;
  tower_stream_.seen = true;
  tower_stream_.last_received_s = now_s;
  tower_stream_.last_frame_id = fact.frame_id;

  const auto it = towers_.find(fact.slot_id);
  if (it != towers_.end()) {
    if (!stamp_is_newer(fact.stamp, it->second.stamp)) {
      const bool duplicate =
        std::isfinite(fact.stamp.observed_at_s) &&
        std::isfinite(it->second.stamp.observed_at_s) &&
        std::fabs(fact.stamp.observed_at_s - it->second.stamp.observed_at_s) <= 1e-9;
      const Ingest result = duplicate ? Ingest::REJECTED_DUPLICATE : Ingest::REJECTED_OLDER;
      ++tower_stream_.rejected;
      tower_stream_.last_reject = result;
      return result;
    }
  }

  const bool usable = fact.staleness_reason(now_s, config_.fact).empty();
  towers_[fact.slot_id] = fact;
  return usable ? Ingest::ACCEPTED : Ingest::ACCEPTED_BUT_UNUSABLE;
}

std::vector<Ingest> Blackboard::ingest_world_state(const std::vector<SlotFact> & items,
                                                   const FactStamp & batch_stamp, double now_s)
{
  std::vector<Ingest> results;
  results.reserve(items.size());
  for (const auto & item : items) {
    SlotFact fact = item;
    // `observed_at_s` 缺失时用批次 stamp 兜底，并**标记为推导值**。
    // 不标的话，一个不填观测时刻的发布者看起来和正常的完全一样。
    if (!std::isfinite(fact.stamp.observed_at_s) || fact.stamp.observed_at_s <= 0.0) {
      fact.stamp.observed_at_s = batch_stamp.observed_at_s;
      fact.stamp.observed_is_derived = true;
    }
    if (!std::isfinite(fact.stamp.received_s) || fact.stamp.received_s <= 0.0) {
      fact.stamp.received_s = batch_stamp.received_s;
    }
    results.push_back(ingest_slot(fact, now_s));
  }
  return results;
}

std::vector<Ingest> Blackboard::ingest_towers(const std::vector<TowerFact> & items,
                                              const FactStamp & batch_stamp, double now_s)
{
  std::vector<Ingest> results;
  results.reserve(items.size());
  for (const auto & item : items) {
    TowerFact fact = item;
    if (!std::isfinite(fact.stamp.observed_at_s) || fact.stamp.observed_at_s <= 0.0) {
      fact.stamp.observed_at_s = batch_stamp.observed_at_s;
      fact.stamp.observed_is_derived = true;
    }
    if (!std::isfinite(fact.stamp.received_s) || fact.stamp.received_s <= 0.0) {
      fact.stamp.received_s = batch_stamp.received_s;
    }
    results.push_back(ingest_tower(fact, now_s));
  }
  return results;
}

Ingest Blackboard::ingest_alignment(const AlignmentFact & fact, double now_s)
{
  ++alignment_stream_.total;
  alignment_stream_.seen = true;
  alignment_stream_.last_received_s = now_s;
  alignment_stream_.last_frame_id = fact.frame_id;

  const auto it = alignments_.find(fact.tower_slot);
  if (it != alignments_.end()) {
    if (!stamp_is_newer(fact.stamp, it->second.stamp)) {
      const bool duplicate =
        std::isfinite(fact.stamp.observed_at_s) &&
        std::isfinite(it->second.stamp.observed_at_s) &&
        std::fabs(fact.stamp.observed_at_s - it->second.stamp.observed_at_s) <= 1e-9;
      const Ingest result = duplicate ? Ingest::REJECTED_DUPLICATE : Ingest::REJECTED_OLDER;
      ++alignment_stream_.rejected;
      alignment_stream_.last_reject = result;
      return result;
    }
  }

  const bool usable = fact.staleness_reason(now_s, config_.fact).empty();
  alignments_[fact.tower_slot] = fact;
  return usable ? Ingest::ACCEPTED : Ingest::ACCEPTED_BUT_UNUSABLE;
}

// ---------------------------------------------------------------- 读
const SlotFact * Blackboard::slot(const std::string & slot_id) const
{
  const auto it = slots_.find(slot_id);
  return it == slots_.end() ? nullptr : &it->second;
}

const TowerFact * Blackboard::tower(const std::string & slot_id) const
{
  const auto it = towers_.find(slot_id);
  return it == towers_.end() ? nullptr : &it->second;
}

const AlignmentFact * Blackboard::alignment(const std::string & tower_slot) const
{
  const auto it = alignments_.find(tower_slot);
  return it == alignments_.end() ? nullptr : &it->second;
}

std::vector<std::string> Blackboard::slot_ids() const
{
  std::vector<std::string> ids;
  ids.reserve(slots_.size());
  // std::map 已按 key 有序，输出稳定（调试与测试都需要稳定顺序）。
  for (const auto & [id, _] : slots_) {
    ids.push_back(id);
  }
  return ids;
}

std::vector<std::string> Blackboard::tower_ids() const
{
  std::vector<std::string> ids;
  ids.reserve(towers_.size());
  for (const auto & [id, _] : towers_) {
    ids.push_back(id);
  }
  return ids;
}

// ---------------------------------------------------------------- 三值查询
Truth Blackboard::slot_truth(const std::string & slot_id,
                             const std::vector<std::string> & accepted_states, double now_s) const
{
  const SlotFact * fact = slot(slot_id);
  if (fact == nullptr) {
    // 从未收到这个槽位。UNKNOWN，不是 FALSE。
    // 把"没收到"当 FALSE 会让行为树去"纠正"一个可能根本不存在的状态。
    counters_.add(Truth::UNKNOWN);
    return Truth::UNKNOWN;
  }
  const Truth answer = fact->truth_for(accepted_states, now_s, config_.fact);
  counters_.add(answer);
  return answer;
}

Truth Blackboard::tower_freshness(const std::string & slot_id, double now_s) const
{
  const TowerFact * fact = tower(slot_id);
  if (fact == nullptr) {
    counters_.add(Truth::UNKNOWN);
    return Truth::UNKNOWN;
  }
  const Truth answer = fact->freshness(now_s, config_.fact);
  counters_.add(answer);
  return answer;
}

Truth Blackboard::alignment_truth(const std::string & tower_slot, double now_s,
                                  double center_tolerance_m) const
{
  const AlignmentFact * fact = alignment(tower_slot);
  if (fact == nullptr) {
    counters_.add(Truth::UNKNOWN);
    return Truth::UNKNOWN;
  }
  const Truth answer = fact->alignment_truth(now_s, config_.fact, center_tolerance_m);
  counters_.add(answer);
  return answer;
}

std::optional<TowerSite> Blackboard::tower_site(const std::string & slot_id, double now_s) const
{
  const TowerFact * fact = tower(slot_id);
  if (fact == nullptr) {
    return std::nullopt;
  }
  // 新鲜度门控必须先过：拿一条 9 秒前的塔状态去放层，塔可能已经被推倒了。
  if (!fact->staleness_reason(now_s, config_.fact).empty()) {
    return std::nullopt;
  }
  return fact->to_site();
}

Blackboard::ProtectionInput Blackboard::protection_inputs(double now_s) const
{
  ProtectionInput input;
  for (const auto & [id, fact] : towers_) {
    const std::string reason = fact.staleness_reason(now_s, config_.fact);
    if (!reason.empty()) {
      // 不可用的塔位被**排除**，不是当成"不合格"。
      // 两者在保护法则里的效果都是"不算数"，但原因必须能区分：
      // 不合格要重搭塔，不可用要重测。
      input.excluded.emplace_back(id, reason);
      continue;
    }
    const auto site = fact.to_site();
    if (!site.has_value()) {
      input.excluded.emplace_back(id, "ZONE_UNRECOGNISED");
      continue;
    }

    TowerLayerTeams teams;
    // 颜色编码 1=RED 2=BLUE，其余（含 0=UNKNOWN）保持 nullopt。
    // **不把 0 猜成任何队**：颜色判错就是送分给对方。
    if (fact.foundation_team_code == 1) {
      teams.foundation = Team::RED;
    } else if (fact.foundation_team_code == 2) {
      teams.foundation = Team::BLUE;
    }
    if (fact.middle_team_code == 1) {
      teams.middle = Team::RED;
    } else if (fact.middle_team_code == 2) {
      teams.middle = Team::BLUE;
    }

    input.sites.push_back(*site);
    input.teams.push_back(teams);
  }
  // sites 与 teams 必须一一对应；上面是同一个循环里 push 的，长度天然一致。
  return input;
}

// ---------------------------------------------------------------- 流健康
bool Blackboard::facts_healthy(double now_s) const
{
  return !world_state_stream_.stale(now_s, config_.fact.max_stream_gap_s) &&
         !tower_stream_.stale(now_s, config_.fact.max_stream_gap_s) &&
         !alignment_stream_.stale(now_s, config_.fact.max_stream_gap_s);
}

// ---------------------------------------------------------------- 导出
std::string Blackboard::summary(double now_s) const
{
  std::ostringstream out;
  out << "slots=" << slots_.size() << " towers=" << towers_.size()
      << " alignments=" << alignments_.size();

  // 断流状态是摘要里最该先看到的东西：一条从没来过的 topic 比"事实不准"更根本。
  out << " streams[";
  out << "ws=" << (world_state_stream_.stale(now_s, config_.fact.max_stream_gap_s) ? "STALE" : "OK");
  out << " tw=" << (tower_stream_.stale(now_s, config_.fact.max_stream_gap_s) ? "STALE" : "OK");
  out << " al=" << (alignment_stream_.stale(now_s, config_.fact.max_stream_gap_s) ? "STALE" : "OK");
  out << "]";

  // 一次查询都没发生时不能显示 U=0 T=0 F=0 —— 那与"一切都正常"无法区分。
  // 明确写成 queries=0，让"没人提问"这件事本身可见。
  if (counters_.total() == 0) {
    out << " truth[queries=0]";
  } else {
    out << " truth[U=" << counters_.unknown << " T=" << counters_.true_count
        << " F=" << counters_.false_count << "]";
  }

  if (estop_) {
    out << " ESTOP";
  }
  if (clock_jumps_ > 0) {
    out << " clock_jumps=" << clock_jumps_;
  }
  if (scan_.busy()) {
    out << " scan=" << scan_.kind() << ":" << scan_.zone();
    if (scan_.expired(now_s)) {
      out << "(expired)";
    }
  }
  return out.str();
}

void Blackboard::clear()
{
  slots_.clear();
  towers_.clear();
  alignments_.clear();
  world_state_stream_ = StreamStatus{};
  tower_stream_ = StreamStatus{};
  alignment_stream_ = StreamStatus{};
  scan_.release();
  counters_ = TruthCounters{};
  estop_ = false;
  // clock_jumps_ 不清：它记录的是时钟本身的行为，与"这次会话收到了什么"无关。
}
}  // namespace nvwa::mission

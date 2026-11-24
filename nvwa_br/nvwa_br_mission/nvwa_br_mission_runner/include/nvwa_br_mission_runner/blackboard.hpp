// 任务层黑板：视觉事实的**唯一**读写通道。
//
// 为什么叫黑板而不是"状态表"
// -------------------------
// 它不是第二份世界状态。`world_state`（视觉侧）是权威；黑板是它的**带门控的投影**：
// 同一条事实进黑板之后可能变成 UNKNOWN（过期/置信度低/坐标系不符），
// 但黑板**从不自己发明事实**，也从不覆盖视觉的结论。
//
// 这一层仍然是纯 C++17，不依赖 ROS。ROS 适配层（`mission_ros`）只做
// "消息 -> 这些结构体"的翻译后调 `ingest_*`。
//
// 四条硬规则
// ---------
// R1. 旧观测不覆盖新观测（按 `observed_at_s` 比，不按收到时刻比）。
// R2. 过期即 UNKNOWN，**不是** FALSE。
// R3. UNKNOWN 与 FALSE 是两条完全不同的事件，各有独立的统计与回调。
// R4. 黑板不订阅速度话题，也不订阅自己的输出（防自环）。
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "nvwa_br_mission_runner/clock.hpp"
#include "nvwa_br_mission_runner/domain.hpp"
#include "nvwa_br_mission_runner/fact.hpp"

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// 摄入结果
// ---------------------------------------------------------------------------
enum class Ingest {
  ACCEPTED,
  REJECTED_OLDER,
  REJECTED_DUPLICATE,
  ACCEPTED_BUT_UNUSABLE,
};

const char * to_string(Ingest result);

bool ingested(Ingest result);

// ---------------------------------------------------------------------------
// 流健康
// ---------------------------------------------------------------------------
struct StreamStatus {
  bool seen = false;
  double last_received_s = 0.0;
  std::uint64_t total = 0;
  std::uint64_t rejected = 0;
  Ingest last_reject = Ingest::ACCEPTED;
  std::string last_frame_id;

  double gap_s(double now_s) const;
  bool stale(double now_s, double max_gap_s) const;
};

// ---------------------------------------------------------------------------
// 扫描请求登记
// ---------------------------------------------------------------------------
class ScanToken
{
public:
  bool acquire(const std::string & kind, const std::string & zone, double now_s,
               double timeout_s);
  void release();
  bool busy() const { return busy_; }
  bool expired(double now_s) const;

  const std::string & kind() const { return kind_; }
  const std::string & zone() const { return zone_; }
  double deadline_s() const { return deadline_s_; }

private:
  bool busy_ = false;
  std::string kind_;
  std::string zone_;
  double deadline_s_ = 0.0;
};

// ---------------------------------------------------------------------------
// 黑板
// ---------------------------------------------------------------------------
class Blackboard
{
public:
  struct Config {
    FactPolicy fact;
    bool verbose = false;
  };

  Blackboard();
  explicit Blackboard(Config config);

  const Config & config() const { return config_; }
  Config & mutable_config() { return config_; }

  // ---------------------------------------------------------------- 写入
  std::vector<Ingest> ingest_world_state(const std::vector<SlotFact> & items,
                                        const FactStamp & batch_stamp, double now_s);

  std::vector<Ingest> ingest_towers(const std::vector<TowerFact> & items,
                                    const FactStamp & batch_stamp, double now_s);

  Ingest ingest_alignment(const AlignmentFact & fact, double now_s);

  // ---------------------------------------------------------------- 读
  const SlotFact * slot(const std::string & slot_id) const;

  const TowerFact * tower(const std::string & slot_id) const;

  const AlignmentFact * alignment(const std::string & tower_slot) const;

  std::vector<std::string> slot_ids() const;
  std::vector<std::string> tower_ids() const;

  // ---------------------------------------------------------------- 三值查询
  Truth slot_truth(const std::string & slot_id, const std::vector<std::string> & accepted_states,
                   double now_s) const;

  Truth tower_freshness(const std::string & slot_id, double now_s) const;

  Truth alignment_truth(const std::string & tower_slot, double now_s,
                        double center_tolerance_m) const;

  std::optional<TowerSite> tower_site(const std::string & slot_id, double now_s) const;

  struct ProtectionInput
  {
    std::vector<TowerSite> sites;
    std::vector<TowerLayerTeams> teams;
    std::vector<std::pair<std::string, std::string>> excluded;
  };
  ProtectionInput protection_inputs(double now_s) const;

  // ---------------------------------------------------------------- 流健康
  const StreamStatus & world_state_stream() const { return world_state_stream_; }
  const StreamStatus & tower_stream() const { return tower_stream_; }
  const StreamStatus & alignment_stream() const { return alignment_stream_; }

  bool facts_healthy(double now_s) const;

  std::uint64_t clock_jumps() const { return clock_jumps_; }
  void note_clock_jump(std::uint64_t total) { clock_jumps_ = total; }

  // ---------------------------------------------------------------- 安全
  void set_estop(bool value) { estop_ = value; }
  bool estop() const { return estop_; }

  // ---------------------------------------------------------------- 扫描
  ScanToken & scan() { return scan_; }
  const ScanToken & scan() const { return scan_; }

  // ---------------------------------------------------------------- 统计
  struct TruthCounters
  {
    std::uint64_t unknown = 0;
    std::uint64_t true_count = 0;
    std::uint64_t false_count = 0;
    void add(Truth value);
    std::uint64_t total() const { return unknown + true_count + false_count; }
  };
  const TruthCounters & counters() const { return counters_; }
  void count(Truth value) { counters_.add(value); }
  void reset_counters() { counters_ = TruthCounters{}; }

  // ---------------------------------------------------------------- 导出
  std::string summary(double now_s) const;

  void clear();

private:
  Config config_{};

  std::map<std::string, SlotFact> slots_;
  std::map<std::string, TowerFact> towers_;
  std::map<std::string, AlignmentFact> alignments_;

  StreamStatus world_state_stream_;
  StreamStatus tower_stream_;
  StreamStatus alignment_stream_;

  ScanToken scan_;
  mutable TruthCounters counters_;
  std::uint64_t clock_jumps_ = 0;
  bool estop_ = false;

  Ingest ingest_slot(const SlotFact & fact, double now_s);
  Ingest ingest_tower(const TowerFact & fact, double now_s);
};
}  // namespace nvwa::mission

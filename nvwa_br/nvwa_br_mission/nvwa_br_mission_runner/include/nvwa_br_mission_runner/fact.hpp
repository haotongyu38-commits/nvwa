// 视觉事实的载体：时间戳、TTL、置信度、来源等级，以及**它们如何变成三值结论**。
//
// 这一层仍然不依赖 ROS。理由与 P1 相同：把"事实过期"和"没看清"的判定与
// 订阅回调绑在一起，就只能靠起节点喂消息来测；而这两件事恰恰是最容易出错、
// 也最需要穷举边界的地方（TTL 到期瞬间、stamp 为 0、乱序到达、置信度过低）。
//
// 三条不可违背的规则（与视觉侧语义完全一致，不另立一套）
// --------------------------------------------------
// R1. **TTL 到期即 UNKNOWN**。过期不是 FALSE —— 过期意味着"我现在不知道"，
//     而不是"我看清它不合格"。把过期当 FALSE 会让任务层去"纠错"一个可能
//     完全正常的现场。
// R2. **UNKNOWN ≠ FALSE**。前者触发重测/换视角，后者触发纠错/换任务。
//     两者绝不共用一条分支（`on_unknown` / `on_false` 是两个不同的回调）。
// R3. **旧观测不覆盖新观测**。乱序到达在 ROS 里是常态（不同 topic、不同队列深度）。
//     允许旧覆盖新会让世界状态在旧值/新值之间抖动，而抖动期间任何基于它的
//     决策都是随机的。
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/contracts.hpp"
#include "nvwa_facts/observation_time.hpp"
#include "nvwa_br_mission_runner/domain.hpp"

namespace nvwa::mission
{
// 复用视觉侧的来源等级与三值类型，**不重新发明一套**。
// 三值的语义必须与视觉侧完全相同，否则两边判断会漂移；这里用 using
// 而不是定义新枚举，就是为了让"只能有一套"这件事在类型上成立。
using SourceLevel = nvwa::facts::SourceLevel;
using VisionTruth = nvwa::facts::TruthValue;

Truth to_truth(VisionTruth value);

std::string source_level_name(SourceLevel level);

// ---------------------------------------------------------------------------
// 时间戳
// ---------------------------------------------------------------------------
constexpr double kClockSkewToleranceS = nvwa::facts::kObservationFutureToleranceS;

struct FactStamp {
  double observed_at_s = 0.0;
  double received_s = 0.0;
  bool observed_is_derived = false;

  std::uint64_t seq = 0;

  double age_s(double now_s) const;

  bool clock_skew_ahead(double now_s) const;

  bool valid() const { return received_s > 0.0 || observed_at_s > 0.0; }
};

bool stamp_is_newer(const FactStamp & incoming, const FactStamp & existing);

// ---------------------------------------------------------------------------
// 事实龄期策略
// ---------------------------------------------------------------------------
struct FactPolicy {
  double max_age_s = 0.500;

  float min_confidence = 0.50F;

  SourceLevel max_usable_level = SourceLevel::L2_SINGLE_3D;

  std::string expected_frame_id = "base_link";

  double max_stream_gap_s = 1.000;
};

// ---------------------------------------------------------------------------
// 单个世界状态槽位
// ---------------------------------------------------------------------------
struct SlotFact {
  FactStamp stamp;
  std::string frame_id;
  std::string group;
  std::string slot_id;
  std::string state;
  std::string detail;
  float confidence = 0.0F;
  SourceLevel source_level = SourceLevel::L3_PRIOR;
  double ttl_s = 0.0;

  Truth freshness(double now_s, const FactPolicy & policy) const;

  Truth truth_for(const std::vector<std::string> & accepted_states, double now_s,
                  const FactPolicy & policy) const;

  std::string staleness_reason(double now_s, const FactPolicy & policy) const;
};

// ---------------------------------------------------------------------------
// 塔位事实
// ---------------------------------------------------------------------------
struct TowerFact {
  FactStamp stamp;
  std::string frame_id;
  std::string slot_id;
  std::string level;
  bool is_public_build_zone = false;

  std::uint8_t state_code = 0;
  std::string state_name;

  double height_m = 0.0;
  double top_edge_m = 0.0;
  double footprint_m = 0.0;
  double verticality_deg = 0.0;
  bool verticality_valid = false;

  std::uint8_t top_face_code = 0;
  std::uint8_t scoring_team_code = 0;

  std::vector<std::string> layers;
  float confidence = 0.0F;
  SourceLevel source_level = SourceLevel::L3_PRIOR;

  bool structurally_complete = false;
  bool alignment_verified = false;
  std::string alignment_reason;
  bool alignment_precise = false;
  bool alignment_requires_edges = false;
  std::int32_t alignment_pair_count = 0;
  std::int32_t alignment_pair_verified = 0;

  std::uint8_t foundation_team_code = 0;
  std::uint8_t middle_team_code = 0;
  std::uint8_t top_face_team_code = 0;

  TopFace top_face() const;
  std::optional<Team> scoring_team() const;

  Truth freshness(double now_s, const FactPolicy & policy) const;
  std::string staleness_reason(double now_s, const FactPolicy & policy) const;

  int layer_count() const { return static_cast<int>(layers.size()); }

  std::optional<TowerSite> to_site() const;
};

// ---------------------------------------------------------------------------
// 层间对齐事实
// ---------------------------------------------------------------------------
struct AlignmentFact {
  FactStamp stamp;
  std::string frame_id;
  std::string tower_slot;
  std::string lower_id;
  std::string upper_id;

  double dx_m = 0.0;
  double dy_m = 0.0;
  double delta_yaw_rad = 0.0;
  double tilt_deg = 0.0;
  double support_overlap_ratio = 0.0;
  double max_extent_m = 0.0;

  bool valid = false;
  float confidence = 0.0F;
  std::string reason;

  SourceLevel source_level = SourceLevel::L1_2D_DEPTH;

  std::int32_t edge_match_count = 0;
  double edge_max_error_m = 0.0;
  double edge_angle_error_deg = 0.0;
  bool edge_alignment_valid = false;
  bool edge_evidence_conflict = false;
  double correction_x_m = 0.0;
  double correction_y_m = 0.0;

  double center_uncertainty_m = 0.0;

  Truth freshness(double now_s, const FactPolicy & policy) const;
  std::string staleness_reason(double now_s, const FactPolicy & policy) const;

  Truth alignment_truth(double now_s, const FactPolicy & policy,
                        double center_tolerance_m) const;
};

// ---------------------------------------------------------------------------
// 源图像的"新鲜度"枚举（供调试可视化）
// ---------------------------------------------------------------------------
enum class Freshness {
  NEVER,
  FRESH,
  STALE,
};

Freshness classify_freshness(bool has_value, double age_s, double max_age_s);
}  // namespace nvwa::mission

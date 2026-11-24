#include "nvwa_br_mission_runner/fact.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace nvwa::mission
{
namespace
{
constexpr double kEps = 1e-9;

double clamp_age(double raw)
{
  if (!std::isfinite(raw)) {
    // NaN 龄期：观测时刻或当前时刻不可用。**返回 +inf** 让它必然判过期。
    // 不能返回 0：那等于说"刚刚观测过"，会把一条完全不可用的事实当成最新的。
    return std::numeric_limits<double>::infinity();
  }
  // P0-3：负龄期超过容差 = 观测来自"未来"，只可能是时钟跳变/跨时钟域/回放。
  // 返回 +inf 让它必然判过期 —— 旧实现夹到 0，等于宣布"刚刚观测"，最坏的一种乐观。
  if (raw < -kClockSkewToleranceS) {
    return std::numeric_limits<double>::infinity();
  }
  return std::max(0.0, raw);
}

bool confidence_ok(float confidence, const FactPolicy & policy)
{
  // NaN 置信度：`NaN < x` 恒 false，裸比较会把它当"够"。显式拒。
  if (!std::isfinite(confidence)) {
    return false;
  }
  return confidence + 1e-6F >= policy.min_confidence;
}

bool level_ok(SourceLevel level, const FactPolicy & policy)
{
  return static_cast<int>(level) <= static_cast<int>(policy.max_usable_level);
}

std::string check_staleness(const FactStamp & stamp, const std::string & frame_id,
                            float confidence, SourceLevel level, double ttl_s, double now_s,
                            const FactPolicy & policy)
{
  if (!stamp.valid()) {
    return "NEVER_OBSERVED";
  }

  // 坐标系：视觉侧的事实都是 base_link 相对量。若消息明确声明了**别的**坐标系，
  // 这些数字就不能直接当 base_link 用（差一个旋转），必须拒。
  //
  // 空串**不**算不匹配：仿真与部分驱动根本不填 frame_id。若把空串也拒掉，
  // 整个任务层在仿真里就无法工作；而"没声明"与"声明了别的"是两件事。
  if (!policy.expected_frame_id.empty() && !frame_id.empty() &&
      frame_id != policy.expected_frame_id) {
    return "FRAME_MISMATCH";
  }

  const double age = stamp.age_s(now_s);

  // 1) 消息自带的 TTL（视觉侧按槽组设定）。
  if (ttl_s > 0.0 && age > ttl_s + kEps) {
    return "TTL_EXPIRED";
  }

  // 2) 任务层的保险丝（见 fact.hpp 的说明：两层保护，不是重复）。
  if (age > policy.max_age_s + kEps) {
    return "AGE_EXCEEDED";
  }

  // 3) 置信度。
  if (!confidence_ok(confidence, policy)) {
    return "LOW_CONFIDENCE";
  }

  // 4) 来源等级。
  if (!level_ok(level, policy)) {
    return "SOURCE_LEVEL_TOO_LOW";
  }

  return std::string{};
}
}  // namespace

// ---------------------------------------------------------------------------
// 三值映射
// ---------------------------------------------------------------------------
Truth to_truth(VisionTruth value)
{
  // 这是**唯一**一处视觉三值与任务层三值的交汇点。
  // 视觉侧若将来加值，这里必须跟着改（switch 没有 default 时会编译告警）。
  switch (value) {
    case VisionTruth::TRUE: return Truth::TRUE;
    case VisionTruth::FALSE: return Truth::FALSE;
    case VisionTruth::UNKNOWN: return Truth::UNKNOWN;
  }
  return Truth::UNKNOWN;
}

std::string source_level_name(SourceLevel level)
{
  return nvwa::facts::to_string(level);
}

// ---------------------------------------------------------------------------
// FactStamp
// ---------------------------------------------------------------------------
double FactStamp::age_s(double now_s) const { return clamp_age(now_s - observed_at_s); }

bool FactStamp::clock_skew_ahead(double now_s) const
{
  if (!std::isfinite(now_s) || !std::isfinite(observed_at_s)) {
    // 时刻不可用：无法断言是超前，交给 age_s() 的 NaN 分支判过期。
    return false;
  }
  return (observed_at_s - now_s) > kClockSkewToleranceS;
}

bool stamp_is_newer(const FactStamp & incoming, const FactStamp & existing)
{
  // 严格大于才算更新。相等 = 同一帧重复投递，不更新。
  //
  // 为什么不比较 received_s：不同 topic 的中间件延迟不同，队列里也可能先入后到。
  // 用 received_s 比会让"晚到的旧消息"覆盖"早到的新消息"，
  // 于是世界状态在两个值之间抖动，而抖动期间任何决策都是随机的。
  if (std::isfinite(incoming.observed_at_s) && std::isfinite(existing.observed_at_s)) {
    return incoming.observed_at_s > existing.observed_at_s + kEps;
  }
  // 任一时刻非有限：无法判定谁新。**返回 false**（不更新）。
  // 不更新比乱更新安全：保留旧值至少是曾经真实观测过的。
  return false;
}

// ---------------------------------------------------------------------------
// SlotFact
// ---------------------------------------------------------------------------
std::string SlotFact::staleness_reason(double now_s, const FactPolicy & policy) const
{
  return check_staleness(stamp, frame_id, confidence, source_level, ttl_s, now_s, policy);
}

Truth SlotFact::freshness(double now_s, const FactPolicy & policy) const
{
  // 注意：这里返回 TRUE/FALSE 是"新鲜/不新鲜"，**不是**"槽位状态合格/不合格"。
  // 命名上容易误用，所以文档里反复强调；真正回答业务问题的只有 truth_for()。
  return staleness_reason(now_s, policy).empty() ? Truth::TRUE : Truth::UNKNOWN;
}

Truth SlotFact::truth_for(const std::vector<std::string> & accepted_states, double now_s,
                          const FactPolicy & policy) const
{
  // 第一道：事实本身还能不能用。
  if (!staleness_reason(now_s, policy).empty()) {
    return Truth::UNKNOWN;
  }

  // 第二道：视觉自己说"没看清"。这是 UNKNOWN 的第二个来源，
  // 与"过期"不是一回事 —— 一条刚出炉的事实也可以是 UNKNOWN（相机被挡住）。
  if (state.empty() || state == "UNKNOWN") {
    return Truth::UNKNOWN;
  }

  // 第三道：看清了，回答问题。
  const bool matched = std::find(accepted_states.begin(), accepted_states.end(), state) !=
                       accepted_states.end();
  return matched ? Truth::TRUE : Truth::FALSE;
}

// ---------------------------------------------------------------------------
// TowerFact
// ---------------------------------------------------------------------------
TopFace TowerFact::top_face() const
{
  switch (top_face_code) {
    case 1: return TopFace::RED;
    case 2: return TopFace::BLUE;
    // 3=MIXED（半红半蓝，侧面上放）。8.1.4 规定两队都不得分 —— 这是**确定**事实。
    case 3: return TopFace::MIXED;
    default:
      // 0 与任何未知编码都归 UNKNOWN。**不把未知编码猜成 MIXED**：
      // MIXED 会让行为树放弃这 40/80 分，而未知只该触发重测。
      return TopFace::UNKNOWN;
  }
}

std::optional<Team> TowerFact::scoring_team() const
{
  switch (scoring_team_code) {
    case 1: return Team::RED;
    case 2: return Team::BLUE;
    default: return std::nullopt;
  }
}

std::string TowerFact::staleness_reason(double now_s, const FactPolicy & policy) const
{
  // 塔事实的 ttl_s 由视觉侧按 "tower" 组设定（vision.yaml 里是 10 s），
  // 但消息里没有逐条的 ttl 字段，所以这里只用任务层的 max_age_s 做门。
  // 这是刻意的更严格：拿 9.9 秒前的塔状态去放下一层，塔可能已经被推倒了。
  return check_staleness(stamp, frame_id, confidence, source_level, 0.0, now_s, policy);
}

Truth TowerFact::freshness(double now_s, const FactPolicy & policy) const
{
  return staleness_reason(now_s, policy).empty() ? Truth::TRUE : Truth::UNKNOWN;
}

std::optional<TowerSite> TowerFact::to_site() const
{
  const auto zone = zone_from_slot(slot_id, level, is_public_build_zone);
  if (!zone.has_value()) {
    // 区域推不出来就不给 TowerSite。守卫拿到一个"区域靠猜"的塔位
    // 会做出错误的区域判定（例如把 L2 判成地面区）。
    return std::nullopt;
  }

  TowerSite site;
  site.slot_id = slot_id;
  site.zone = *zone;
  site.is_public = is_public_build_zone || *zone == Zone::L1_PUBLIC || *zone == Zone::L2;
  site.layers = layer_count();
  site.structurally_complete = structurally_complete;
  site.alignment_verified = alignment_verified;
  site.alignment_precise = alignment_precise;
  site.top_face = top_face();
  return site;
}

// ---------------------------------------------------------------------------
// AlignmentFact
// ---------------------------------------------------------------------------
std::string AlignmentFact::staleness_reason(double now_s, const FactPolicy & policy) const
{
  // 对齐事实消息里没有 ttl 字段；同样只受任务层 max_age_s 约束。
  return check_staleness(stamp, frame_id, confidence, source_level, 0.0, now_s, policy);
}

Truth AlignmentFact::freshness(double now_s, const FactPolicy & policy) const
{
  return staleness_reason(now_s, policy).empty() ? Truth::TRUE : Truth::UNKNOWN;
}

Truth AlignmentFact::alignment_truth(double now_s, const FactPolicy & policy,
                                     double center_tolerance_m) const
{
  if (!staleness_reason(now_s, policy).empty()) {
    return Truth::UNKNOWN;
  }

  // 视觉自己说"没看清"（LOWER_UNOBSERVABLE / UPPER_UNOBSERVABLE 等）。
  if (!valid) {
    return Truth::UNKNOWN;
  }

  // 边线证据与中心证据互相矛盾 -> UNKNOWN，**不挑一个信**。
  if (edge_evidence_conflict) {
    return Truth::UNKNOWN;
  }

  // `valid=true` 且 `edge_alignment_valid=false`：只代表中心/偏航/支撑合格，
  // 棱线证据缺席。此时"对齐了没有"这个问题的答案是"不知道"，
  // 不能算 TRUE（S0 建立这个区分的理由）。
  if (!edge_alignment_valid) {
    return Truth::UNKNOWN;
  }

  // σ 感知判定：点估计在容差内但不确定度大到无法排除超限时，不下结论。
  //
  // 对 10 mm 门限，点估计 9.9 mm 且 σ=6 mm 时不能宣布"合格"。
  // 判据是"点估计 - 2σ 已经超出容差" -> 明确不合格(FALSE)；
  // 若点估计本身超限但 σ 很大 -> 仍是不合格（点估计超了，且不确定性只会更糟）。
  // 其余"点估计在容差内但 σ 大到跨过容差"的情形 -> UNKNOWN（要求重测）。
  const double offset = std::hypot(dx_m, dy_m);
  if (!std::isfinite(offset)) {
    return Truth::UNKNOWN;
  }

  const double sigma = center_uncertainty_m;
  if (std::isnan(sigma)) {
    // NaN = 无法估计不确定度（视觉侧的约定：不可观测的自由度用 NaN，不是 0）。
    // 此时不能宣布合格 —— 那等于用"未知的不确定度"当作"不确定度为零"。
    return Truth::UNKNOWN;
  }
  if (!std::isfinite(sigma) || sigma < 0.0) {
    // +inf 或负值都是异常。
    return Truth::UNKNOWN;
  }

  if (offset > center_tolerance_m + kEps) {
    // 点估计超限：确实不合格。即使 σ 很大，点估计已经出了容差。
    return Truth::FALSE;
  }
  if (offset + 2.0 * sigma > center_tolerance_m + kEps) {
    // 点估计在容差内，但 2σ 上界跨过了容差 -> 证据不足以宣布合格。
    return Truth::UNKNOWN;
  }
  return Truth::TRUE;
}

// ---------------------------------------------------------------------------
// Freshness
// ---------------------------------------------------------------------------
Freshness classify_freshness(bool has_value, double age_s, double max_age_s)
{
  if (!has_value) {
    return Freshness::NEVER;
  }
  if (!std::isfinite(age_s)) {
    // NaN/inf 龄期：不知道多旧 -> 当作过期，而不是当作新鲜。
    return Freshness::STALE;
  }
  return age_s <= max_age_s + kEps ? Freshness::FRESH : Freshness::STALE;
}
}  // namespace nvwa::mission

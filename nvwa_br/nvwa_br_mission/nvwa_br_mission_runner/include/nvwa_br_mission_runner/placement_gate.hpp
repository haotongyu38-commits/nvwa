// 精确放置的**单入口**授权（R1-3 / P0-2）。
//
// 为什么要有这个文件：`allows_precise_placement()` 早就存在，但任务层
// `AlignmentFact::alignment_truth()` 从来没有调用它 —— 每个消费者各自决定
// "够不够精确"，语义必然分叉。这里把全部必要条件集中到一处，只回答一个问题：
//
//     **这次放置，凭现有证据，允许我不允许动？**
//
// 三条铁律：
//   1. 证据不足一律 `UNKNOWN`，**绝不**降级成 `FALSE` —— 把"看不清"当"放歪了"
//      会诱导行为树在同一处重放一层，而那一层可能放得好好的。
//      `MEASURED_OUT_OF_TOLERANCE` 是唯一允许给出 `FALSE` 的档，它必须由
//      **测量**得出（`offset > tolerance`），而不是由缺失推导。
//   2. `L0_ROI_3D` 只是**资格**，不是结论。有 L0 仍可能在 2σ 边界上不确定。
//   3. 默认 `shadow_mode = true`：正常工况下只记录"本来会授权"，`may_issue_motion`
//      恒为 false。必须先跑 G2 实测看 L0 命中率与拒绝原因分布，才允许显式关闭
//      shadow —— 顺序反了会把系统锁死或放开。
//
// 头文件内联实现：本模块是纯函数、无状态、无 ROS 依赖，放到头里可以避免改动
// `mission_domain` 的源文件列表（本轮风险最小化）。要拆成 .cpp + .hpp 随时可以。
#pragma once

#include <cmath>
#include <cstdint>
#include <string>

#include "nvwa_facts/contracts.hpp"

namespace nvwa::mission
{
enum class PlacementVerdict : std::uint8_t {
  PASSED = 0,
  MEASURED_OUT_OF_TOLERANCE = 1,
  UNKNOWN_UNOBSERVABLE = 2,
  UNKNOWN_STALE = 3,
  UNKNOWN_INSUFFICIENT_EVIDENCE = 4,
};

struct PlacementDecision {
  nvwa::facts::TruthValue truth = nvwa::facts::TruthValue::UNKNOWN;
  PlacementVerdict verdict = PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE;
  std::string reason;
  std::string recommended_next_observation;
  bool may_issue_motion = false;
};

struct PlacementInput {
  // --- 观测时刻与新鲜度 ---
  double observed_at_s = 0.0;
  double now_s = 0.0;
  double max_age_s = 0.0;
  bool clock_skew = false;

  // --- 上游事实是否可用 ---
  bool alignment_valid = false;
  bool structure_usable = false;
  bool rule_eligible = false;

  // --- 坐标系契约（审查项 3/10）---
  // 位姿是否已经是**车体系**(x前/y左/z上)。
  // false = 只有相机光轴系(x右/y下/z前)：轴语义没映射到车体，
  // 拿它算"前向/横向"就是把右当成前。默认 false —— 新的必要条件不许被静默满足。
  bool pose_frame_in_robot_frame = false;

  // --- 证据质量 ---
  nvwa::facts::SourceLevel source_level = nvwa::facts::SourceLevel::L3_PRIOR;
  bool edge_alignment_valid = false;
  bool edge_evidence_conflict = false;

  // --- 几何 ---
  double center_offset_m = 0.0;
  double center_uncertainty_m = 0.0;
  double tolerance_m = 0.0;
};

namespace placement_detail
{
inline PlacementDecision unknown(
  PlacementVerdict verdict, std::string reason, std::string next_observation)
{
  PlacementDecision decision;
  decision.truth = nvwa::facts::TruthValue::UNKNOWN;
  decision.verdict = verdict;
  decision.reason = std::move(reason);
  decision.recommended_next_observation = std::move(next_observation);
  decision.may_issue_motion = false;
  return decision;
}

inline PlacementDecision failed(std::string reason)
{
  PlacementDecision decision;
  decision.truth = nvwa::facts::TruthValue::FALSE;
  decision.verdict = PlacementVerdict::MEASURED_OUT_OF_TOLERANCE;
  decision.reason = std::move(reason);
  decision.may_issue_motion = false;
  return decision;
}
}  // namespace placement_detail

inline PlacementDecision authorize_placement(
  const PlacementInput & in, bool shadow_mode = true)
{
  using nvwa::facts::SourceLevel;
  using placement_detail::failed;
  using placement_detail::unknown;

  // 0. 时刻本身不可用（NaN now / 无观测时刻）—— 连"有多旧"都说不出来。
  if (!std::isfinite(in.now_s)) {
    return unknown(
      PlacementVerdict::UNKNOWN_STALE, "TIME_UNUSABLE",
      "REOBSERVE_SAME_VIEW");
  }
  // 1. 时钟错乱优先于"过期"：两者现象不同，排查方向也不同。
  if (in.clock_skew) {
    return unknown(
      PlacementVerdict::UNKNOWN_STALE, "CLOCK_SKEW",
      "REOBSERVE_SAME_VIEW");
  }
  // 2. 过期。
  if (!(in.now_s - in.observed_at_s <= in.max_age_s)) {
    return unknown(
      PlacementVerdict::UNKNOWN_STALE, "OBSERVATION_EXPIRED",
      "REOBSERVE_SAME_VIEW");
  }
  // 3. 塔结构不可用（可能只是对齐新鲜，结构早已过期 —— P0-1）。
  if (!in.structure_usable) {
    return unknown(
      PlacementVerdict::UNKNOWN_STALE, "STRUCTURE_NOT_USABLE",
      "REOBSERVE_SAME_VIEW");
  }
  // 4. 规则不允许：这不是观测问题，换视角也没用。
  if (!in.rule_eligible) {
    return unknown(
      PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "RULE_NOT_ELIGIBLE", "");
  }
  // 5. 没有对齐结论 —— 根本没测到，不是"放歪了"。
  if (!in.alignment_valid) {
    return unknown(
      PlacementVerdict::UNKNOWN_UNOBSERVABLE, "ALIGNMENT_UNOBSERVABLE",
      "OBSERVE_FROM_BETTER_VIEW");
  }
  // 6. 等级不够。判据走 contracts.hpp 的 allows_precise_placement()，
  //    不在这里重写一遍 —— 两处各写一份，改一处漏一处就会语义分叉。
  if (!nvwa::facts::allows_precise_placement(in.source_level)) {
    // reason 是机器可读契约，**不加后缀**：消费者按字符串匹配，加个等级后缀
    // 会让所有匹配静默失效。等级信息走日志，不走 reason。
    return unknown(
      PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "NEED_HIGHER_QUALITY_VIEW",
      "OBSERVE_FROM_BETTER_VIEW");
  }
  // 6.5 位姿坐标系没映射到车体系：本轮的 PnP 输出在 camera_optical_frame
  //     (x右/y下/z前)，未声明相机安装标定时无法转成车前/车左。这种坐标不能
  //     用来授权精确放置 —— 换视角也解决不了，必须先补安装标定。
  if (!in.pose_frame_in_robot_frame) {
    return unknown(
      PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "POSE_FRAME_NOT_ROBOT",
      "DECLARE_CAMERA_MOUNT");
  }
  // 7. 只有中心点、没有棱线配对：二维结论不足以授权三维精放。
  if (!in.edge_alignment_valid) {
    return unknown(
      PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "NO_EDGE_EVIDENCE",
      "OBSERVE_FROM_BETTER_VIEW");
  }
  // 8. 证据互相矛盾：不挑一个信。
  if (in.edge_evidence_conflict) {
    return unknown(
      PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "EVIDENCE_CONFLICT",
      "OBSERVE_FROM_BETTER_VIEW");
  }
  // 9. 不确定度不可估计（NaN）：不能当 0 用。
  if (!std::isfinite(in.center_uncertainty_m) || in.center_uncertainty_m < 0.0) {
    return unknown(
      PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "UNCERTAINTY_UNKNOWN",
      "OBSERVE_FROM_BETTER_VIEW");
  }
  if (!std::isfinite(in.center_offset_m) || !std::isfinite(in.tolerance_m) ||
    in.tolerance_m <= 0.0)
  {
    return unknown(
      PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "GEOMETRY_UNKNOWN",
      "OBSERVE_FROM_BETTER_VIEW");
  }
  // 10. 唯一允许判 FALSE 的档：**测得**超限。测量本身可靠（有 L0、有棱线、有
  //     不确定度），只是位置确实偏了超过容差 —— 这是可以去纠错的事实。
  if (in.center_offset_m > in.tolerance_m) {
    return failed("MEASURED_OUT_OF_TOLERANCE");
  }
  // 11. 2σ 上界仍在容差边缘：测得"没超"，但证据不足以宣布合格。
  //     注意这里**不**升级成 FALSE：它既可能真好，也可能只是这次测偏了。
  const double upper = in.center_offset_m + 2.0 * in.center_uncertainty_m;
  if (upper > in.tolerance_m) {
    return unknown(
      PlacementVerdict::UNKNOWN_INSUFFICIENT_EVIDENCE, "UNCERTAIN_BOUNDARY",
      "REOBSERVE_SAME_VIEW");
  }

  PlacementDecision decision;
  decision.truth = nvwa::facts::TruthValue::TRUE;
  decision.verdict = PlacementVerdict::PASSED;
  decision.reason = shadow_mode ? "PASSED_SHADOW" : "PASSED";
  // shadow 模式下**不授权**：只记录"本来会授权"，用于统计 L0 命中率。
  decision.may_issue_motion = !shadow_mode;
  return decision;
}

// ---------------------------------------------------------------------------
// 动作**之后**的校验：发送动作完成 != 真实完成。
//
// 放置动作返回 SUCCESS 只说明"机械臂走完了预定轨迹"，不说明方块真的落到位。
// 唯一能证明完成的是**动作之后的一次新观测**，而且这次观测的时间戳必须比
// 动作前的更晚（否则就是拿旧数据冒充新结果）。
// ---------------------------------------------------------------------------
enum class PostActionVerdict : std::uint8_t
{
  CONFIRMED = 0,
  PLACEMENT_WRONG = 1,
  ACTION_FAILED = 2,
  UNKNOWN_NOT_REOBSERVED = 3,
  UNKNOWN_PRECONDITION_NOT_PASSED = 4,
};

struct PostActionDecision
{
  nvwa::facts::TruthValue truth = nvwa::facts::TruthValue::UNKNOWN;
  PostActionVerdict verdict = PostActionVerdict::UNKNOWN_NOT_REOBSERVED;
  std::string reason;
  std::string recommended_next_observation;
  bool retry_placement = false;
};

namespace post_action_detail
{
inline PostActionDecision make(
  nvwa::facts::TruthValue truth, PostActionVerdict verdict, std::string reason,
  std::string next = "", bool retry = false)
{
  PostActionDecision d;
  d.truth = truth;
  d.verdict = verdict;
  d.reason = std::move(reason);
  d.recommended_next_observation = std::move(next);
  d.retry_placement = retry;
  return d;
}
}  // namespace post_action_detail

inline PostActionDecision verify_placement_after_action(
  const PlacementInput & pre, const PlacementInput & post, bool action_succeeded)
{
  using nvwa::facts::TruthValue;
  using post_action_detail::make;

  // 前置条件本来就没过：这个动作就不该被发出。此时"完成了"没有意义。
  if (authorize_placement(pre, /*shadow_mode=*/false).verdict != PlacementVerdict::PASSED) {
    return make(
      TruthValue::UNKNOWN, PostActionVerdict::UNKNOWN_PRECONDITION_NOT_PASSED,
      "PRECONDITION_NOT_PASSED", "REOBSERVE_SAME_VIEW");
  }
  // 动作本身失败：可能是卡住、可能被急停，**不等于放歪**。
  if (!action_succeeded) {
    return make(
      TruthValue::UNKNOWN, PostActionVerdict::ACTION_FAILED, "ACTION_FAILED",
      "REOBSERVE_SAME_VIEW", true);
  }
  // 事后观测必须比事前更新。相等或更旧 = 复用了动作前的数据。
  if (!(post.observed_at_s > pre.observed_at_s)) {
    return make(
      TruthValue::UNKNOWN, PostActionVerdict::UNKNOWN_NOT_REOBSERVED,
      "POST_OBSERVATION_NOT_NEWER", "REOBSERVE_SAME_VIEW", true);
  }
  const PlacementDecision after = authorize_placement(post, /*shadow_mode=*/false);
  if (after.verdict == PlacementVerdict::PASSED) {
    return make(TruthValue::TRUE, PostActionVerdict::CONFIRMED, "CONFIRMED_AFTER_ACTION");
  }
  if (after.verdict == PlacementVerdict::MEASURED_OUT_OF_TOLERANCE) {
    return make(
      TruthValue::FALSE, PostActionVerdict::PLACEMENT_WRONG, after.reason,
      "REOBSERVE_SAME_VIEW", true);
  }
  // 动作成功但事后看不清：**不许当成功**。
  return make(
    TruthValue::UNKNOWN, PostActionVerdict::UNKNOWN_NOT_REOBSERVED, after.reason,
    after.recommended_next_observation, false);
}
}  // namespace nvwa::mission

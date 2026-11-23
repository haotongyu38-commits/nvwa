// 异步动作节点：把"用固定虚拟耗时宣布成功"从类型上排除掉。
//
// 这是 P3 最重要的一个结构决定
// --------------------------
// 参考项目的实现形态是：
//
//     if (bb.now - self._started < self.duration_of(bb)) return RUNNING
//     # 到点即执行动作体，动作体没抛异常就算 SUCCESS
//
// 在仿真里这没问题；在实机上它的含义是"我发了一个放塔层的目标，等了 4 秒，
// 所以我成功了"。任务层绝不能这样。
//
// 所以本类型的构造签名里：
//   * **没有** `duration` 参数 —— "等到时间就成功"写不出来；
//   * `PostCheck` 是**必需**构造参数，且为空时构造期抛异常 —— 没有后验判据的
//     动作在设计上无法构造。
//
// 一次动作的生命周期（四个阶段，缺一不可）
// ----------------------------------------
//
//   IDLE --提交 goal--> AWAIT_RESULT --Result=SUCCESS--> AWAIT_POST_CHECK --后验 TRUE--> SUCCESS
//                            |                                  |
//                    Result 非 SUCCESS                  后验 FALSE / 窗口到期
//                            |                                  |
//                         FAILURE                           FAILURE
//
// 三种"看起来像成功但不是"的情况必须区分开：
//
// | 情况 | 结果 | 理由 |
// |------|------|------|
// | Result=SUCCESS，后验最终合格 | SUCCESS | 唯一允许的 SUCCESS |
// | Result=SUCCESS，后验窗口内没到事实 | `POST_CHECK_TIMEOUT` | 不能"先算成功"再补验证 |
// | Result=SUCCESS，后验到的是动作**之前**的事实 | `POST_CHECK_STALE` | 验的不是这次动作 |
// | Result=SUCCESS，后验 UNKNOWN 到窗口结束 | `UNOBSERVABLE` | UNKNOWN 不是 SUCCESS |
// | Result=SUCCESS，后验 FALSE | `POST_CHECK_REJECTED` | 看清了但不合格 |
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <cmath>
#include <string>

#include "nvwa_br_mission_runner/bt.hpp"
#include "nvwa_br_mission_runner/domain.hpp"
#include "nvwa_br_mission_runner/fact.hpp"

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// 动作结果状态
// ---------------------------------------------------------------------------
enum class ActionResultStatus : std::uint8_t {
  SUCCESS = 0,
  TIMEOUT = 1,
  UNOBSERVABLE = 2,
  COLLISION_RISK = 3,
  TF_UNAVAILABLE = 4,
  PREEMPTED = 5,

  GOAL_REJECTED = 0xFF,

  ABORTED = 0xFE,
};

const char * to_string(ActionResultStatus status);

enum class ActionFailure {
  NONE,
  RESULT_TIMEOUT,
  RESULT_TIMEOUT_SERVER,
  RESULT_UNOBSERVABLE,
  RESULT_COLLISION_RISK,
  RESULT_TF_UNAVAILABLE,
  RESULT_PREEMPTED,
  RESULT_REJECTED,
  SUBMIT_REJECTED,
  POST_CHECK_TIMEOUT,
  POST_CHECK_STALE,
  POST_CHECK_REJECTED,
  UNOBSERVABLE,
  CANCELLED,
};

const char * to_string(ActionFailure failure);

// ---------------------------------------------------------------------------
// Goal 所有权令牌
// ---------------------------------------------------------------------------
struct GoalToken {
  std::uint64_t generation = 0;
  std::string owner;

  bool valid() const { return generation > 0 && !owner.empty(); }
  bool operator==(const GoalToken & other) const
  {
    return generation == other.generation && owner == other.owner;
  }
  bool operator!=(const GoalToken & other) const { return !(*this == other); }
};

std::string to_string(const GoalToken & token);

// ---------------------------------------------------------------------------
// 请求与结果
// ---------------------------------------------------------------------------
enum class ActionRoute : std::uint8_t {
  ALIGN = 0,
  PLACE = 1,
  UNSUPPORTED = 2,
};

inline ActionRoute route_for_kind(const std::string & kind)
{
  if (kind == "PLACE_LAYER") {
    return ActionRoute::PLACE;
  }
  if (kind == "ALIGN") {
    return ActionRoute::ALIGN;
  }
  return ActionRoute::UNSUPPORTED;
}

struct ActionRequest {
  std::string kind;
  std::string target_id;
  std::uint8_t layer = 0;
  double target_pose[3] = {0.0, 0.0, 0.0};
  double tolerances[3] = {0.010, 0.010, 0.05};
  double goal_timeout_s = 4.0;
  std::string frame_id = "base_link";
};

constexpr double kMaxGoalTimeoutS = 10.0;

inline std::string validate_action_request(const ActionRequest & request)
{
  if (route_for_kind(request.kind) == ActionRoute::UNSUPPORTED) {
    return "UNSUPPORTED_ACTION_KIND: " + request.kind;
  }

  // 坐标系：两个 Action 的 `Pose2D` 都隐含"底盘坐标系"，消息里没有 frame 字段。
  // 发送方声明了别的坐标系却按 base_link 解释，是纯粹的几何错误 —— 挡住。
  if (request.frame_id != "base_link") {
    return "FRAME_UNSUPPORTED: " + request.frame_id;
  }

  // 位姿与容差必须有限。NaN 位姿送到服务端会变成"未定义的移动"，
  // 而 NaN 容差会让"是否到位"的比较恒为 false（永远不到位的移动）。
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(request.target_pose[i])) {
      return "NONFINITE_POSE";
    }
    if (!std::isfinite(request.tolerances[i])) {
      return "NONFINITE_TOLERANCE";
    }
    if (request.tolerances[i] <= 0.0) {
      return "NONPOSITIVE_TOLERANCE";
    }
  }

  // 超时：0/负数/无穷/过大 -> 车可能一直动。
  if (!std::isfinite(request.goal_timeout_s) || request.goal_timeout_s <= 0.0) {
    return "INVALID_TIMEOUT";
  }
  if (request.goal_timeout_s > kMaxGoalTimeoutS) {
    return "TIMEOUT_TOO_LARGE";
  }

  // 只有放置动作真的用 layer（0=底 1=中 2=顶）。
  if (route_for_kind(request.kind) == ActionRoute::PLACE) {
    if (request.layer > 2) {
      return "INVALID_LAYER";
    }
    if (request.target_id.empty()) {
      return "EMPTY_TARGET_ID";
    }
  }
  return std::string();
}

struct ActionOutcome {
  GoalToken token;
  ActionResultStatus status = ActionResultStatus::SUCCESS;
  std::string message;
  double received_at_s = 0.0;
};

// ---------------------------------------------------------------------------
// 传输层
// ---------------------------------------------------------------------------
class ActionTransport
{
public:
  virtual ~ActionTransport() = default;

  virtual bool submit(const ActionRequest & request, const GoalToken & token) = 0;

  virtual void cancel(const GoalToken & token) = 0;

  virtual std::optional<ActionOutcome> poll() = 0;
};

using ActionTransportPtr = std::shared_ptr<ActionTransport>;

// ---------------------------------------------------------------------------
// 后验判据
// ---------------------------------------------------------------------------
struct PostCheckResult {
  Truth truth = Truth::UNKNOWN;
  std::string reason;
  FactStamp evidence;
};

using PostCheck = std::function<PostCheckResult(const Blackboard &, double now_s)>;

// ---------------------------------------------------------------------------
// 异步动作节点
// ---------------------------------------------------------------------------
class AsyncActionNode final : public Node
{
public:
  enum class Phase {
    IDLE,
    AWAIT_RESULT,
    AWAIT_POST_CHECK,
    DONE,
  };

  AsyncActionNode(std::string name, ActionRequest request, PostCheck post_check,
                  ActionBudget budget, ActionTransportPtr transport);

  TickStatus tick(Blackboard & bb, const TickContext & ctx) override;
  void halt(Blackboard & bb) override;

  // ---------------------------------------------------------------- 诊断
  Phase phase() const { return phase_; }
  ActionFailure failure() const { return failure_; }
  const std::string & detail() const { return detail_; }

  TickStatus last_status() const { return last_status_; }
  std::uint64_t generation() const { return token_.generation; }
  const GoalToken & token() const { return token_; }
  double submitted_at_s() const { return submitted_at_s_; }

  bool in_flight() const
  {
    return phase_ == Phase::AWAIT_RESULT || phase_ == Phase::AWAIT_POST_CHECK;
  }

  std::uint64_t stale_results_dropped() const { return stale_results_dropped_; }
  std::uint64_t results_received() const { return results_received_; }
  std::uint64_t cancels_sent() const { return cancels_sent_; }

  const ActionRequest & request() const { return request_; }
  const ActionBudget & budget() const { return budget_; }

private:
  TickStatus begin(Blackboard & bb, const TickContext & ctx);
  TickStatus await_result(const TickContext & ctx);
  TickStatus await_post_check(const Blackboard & bb, const TickContext & ctx);
  TickStatus on_result(const ActionOutcome & outcome, const TickContext & ctx);
  TickStatus conclude(TickStatus status);
  void reset_per_run();

  ActionRequest request_;
  PostCheck post_check_;
  ActionBudget budget_;
  ActionTransportPtr transport_;

  Phase phase_ = Phase::IDLE;
  TickStatus last_status_ = TickStatus::FAILURE;

  GoalToken token_;
  double submitted_at_s_ = 0.0;

  bool result_deadline_set_ = false;
  double result_deadline_s_ = 0.0;

  bool post_deadline_set_ = false;
  double post_deadline_s_ = 0.0;

  bool saw_new_evidence_ = false;
  bool saw_stale_evidence_ = false;
  std::string detail_;

  ActionFailure failure_ = ActionFailure::NONE;
  std::uint64_t stale_results_dropped_ = 0;
  std::uint64_t results_received_ = 0;
  std::uint64_t cancels_sent_ = 0;
};

const char * to_string(AsyncActionNode::Phase phase);
}  // namespace nvwa::mission

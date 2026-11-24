#include "nvwa_br_mission_runner/action_node.hpp"

#include <atomic>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace nvwa::mission
{
namespace
{
constexpr double kEps = 1e-9;

constexpr int kMaxPollsPerTick = 8;

std::uint64_t next_generation()
{
  static std::atomic<std::uint64_t> counter{0};
  return ++counter;
}
}  // namespace

const char * to_string(ActionResultStatus status)
{
  switch (status) {
    case ActionResultStatus::SUCCESS: return "SUCCESS";
    case ActionResultStatus::TIMEOUT: return "TIMEOUT";
    case ActionResultStatus::UNOBSERVABLE: return "UNOBSERVABLE";
    case ActionResultStatus::COLLISION_RISK: return "COLLISION_RISK";
    case ActionResultStatus::TF_UNAVAILABLE: return "TF_UNAVAILABLE";
    case ActionResultStatus::PREEMPTED: return "PREEMPTED";
    case ActionResultStatus::GOAL_REJECTED: return "GOAL_REJECTED";
    case ActionResultStatus::ABORTED: return "ABORTED";
  }
  return "RESULT_UNKNOWN";
}

const char * to_string(ActionFailure failure)
{
  switch (failure) {
    case ActionFailure::NONE: return "NONE";
    case ActionFailure::RESULT_TIMEOUT: return "RESULT_TIMEOUT";
    case ActionFailure::RESULT_TIMEOUT_SERVER: return "RESULT_TIMEOUT_SERVER";
    case ActionFailure::RESULT_UNOBSERVABLE: return "RESULT_UNOBSERVABLE";
    case ActionFailure::RESULT_COLLISION_RISK: return "RESULT_COLLISION_RISK";
    case ActionFailure::RESULT_TF_UNAVAILABLE: return "RESULT_TF_UNAVAILABLE";
    case ActionFailure::RESULT_PREEMPTED: return "RESULT_PREEMPTED";
    case ActionFailure::RESULT_REJECTED: return "RESULT_REJECTED";
    case ActionFailure::SUBMIT_REJECTED: return "SUBMIT_REJECTED";
    case ActionFailure::POST_CHECK_TIMEOUT: return "POST_CHECK_TIMEOUT";
    case ActionFailure::POST_CHECK_STALE: return "POST_CHECK_STALE";
    case ActionFailure::POST_CHECK_REJECTED: return "POST_CHECK_REJECTED";
    case ActionFailure::UNOBSERVABLE: return "UNOBSERVABLE";
    case ActionFailure::CANCELLED: return "CANCELLED";
  }
  return "FAILURE_UNKNOWN";
}

std::string to_string(const GoalToken & token)
{
  return token.owner + "#" + std::to_string(token.generation);
}

const char * to_string(AsyncActionNode::Phase phase)
{
  switch (phase) {
    case AsyncActionNode::Phase::IDLE: return "IDLE";
    case AsyncActionNode::Phase::AWAIT_RESULT: return "AWAIT_RESULT";
    case AsyncActionNode::Phase::AWAIT_POST_CHECK: return "AWAIT_POST_CHECK";
    case AsyncActionNode::Phase::DONE: return "DONE";
  }
  return "PHASE_UNKNOWN";
}

// ---------------------------------------------------------------------------
// 构造
// ---------------------------------------------------------------------------
AsyncActionNode::AsyncActionNode(std::string name, ActionRequest request, PostCheck post_check,
                                 ActionBudget budget, ActionTransportPtr transport)
: Node(std::move(name)),
  request_(std::move(request)),
  post_check_(std::move(post_check)),
  budget_(budget),
  transport_(std::move(transport))
{
  // 后验判据是**必需**的，不是可选回调。
  //
  // 这一条就是"用固定虚拟耗时宣布成功"在类型上写不出来的原因：没有后验判据，
  // 这个节点根本构造不出来。C++ 无法用 std::function 在编译期拒绝空值，
  // 所以退一步用构造期抛异常 —— 效果相同（进程起不来，而不是悄悄跑错）。
  if (!post_check_) {
    throw std::invalid_argument(
      "AsyncActionNode 必须有后验判据（PostCheck）："
      "没有它就只能靠「到时间了」宣布成功，这正是任务层不允许的");
  }

  if (!transport_) {
    throw std::invalid_argument("AsyncActionNode 需要非空传输层");
  }

  // 时间预算必须在构造期就是有意义的正数。
  // `timeout_s <= 0` 意味着"立刻超时"，那从来不是本意，只可能是漏填；
  // 静默接受会让动作永远失败而没人知道为什么。
  if (!(budget_.timeout_s > 0.0)) {
    throw std::invalid_argument("ActionBudget::timeout_s 必须 > 0（漏填会让动作永远超时）");
  }
  if (budget_.post_check_window_s < 0.0) {
    throw std::invalid_argument("ActionBudget::post_check_window_s 不能为负");
  }
}

// ---------------------------------------------------------------------------
// tick
// ---------------------------------------------------------------------------
TickStatus AsyncActionNode::tick(Blackboard & bb, const TickContext & ctx)
{
  switch (phase_) {
    case Phase::IDLE:
      return begin(bb, ctx);
    case Phase::AWAIT_RESULT:
      return await_result(ctx);
    case Phase::AWAIT_POST_CHECK:
      return await_post_check(bb, ctx);
    case Phase::DONE:
      // 结论已经作出。重复 tick 返回同一结论，**不会**再提交新 goal。
      // 重复提交会让"父节点重 tick 一次"变成"真的又做了一遍"。
      return last_status_;
  }
  return TickStatus::FAILURE;
}

TickStatus AsyncActionNode::begin(Blackboard & bb, const TickContext & ctx)
{
  (void)bb;

  reset_per_run();

  // 先分配 token 再提交：token 必须由本节点生成（见 `ActionTransport` 的说明）。
  GoalToken token;
  token.generation = next_generation();
  token.owner = name();
  token_ = token;
  submitted_at_s_ = ctx.now_s;
  result_deadline_set_ = true;
  result_deadline_s_ = ctx.now_s + budget_.timeout_s;

  if (!transport_->submit(request_, token_)) {
    failure_ = ActionFailure::SUBMIT_REJECTED;
    detail_ = "传输层拒绝了 goal（没有可用 server？）";
    return conclude(TickStatus::FAILURE);
  }

  phase_ = Phase::AWAIT_RESULT;
  return TickStatus::RUNNING;
}

TickStatus AsyncActionNode::await_result(const TickContext & ctx)
{
  // 排空队列（有界）。这里**必须**按 token 过滤：
  // 队列里出现上一代 goal 的结果是正常情况（那正是超时后迟到的那一条）。
  for (int i = 0; i < kMaxPollsPerTick; ++i) {
    std::optional<ActionOutcome> outcome = transport_->poll();
    if (!outcome.has_value()) {
      break;
    }

    if (outcome->token != token_) {
      // 迟到的旧结果。丢弃 + 计数 + 留原因码。
      // 不丢弃的话，一个超时后迟到的 Result 会被当成本次动作的结果，
      // 现场表现为"偶尔莫名成功/失败"。
      ++stale_results_dropped_;
      set_reason("STALE_RESULT_DROPPED");
      continue;
    }

    ++results_received_;
    return on_result(*outcome, ctx);
  }

  if (result_deadline_set_ && ctx.now_s >= result_deadline_s_ - kEps) {
    // 超时：先 cancel 再报失败，顺序不能反。
    // 先报失败再 cancel 的话，中间那段时间"任务层已经放弃但 goal 还在跑"。
    transport_->cancel(token_);
    ++cancels_sent_;
    failure_ = ActionFailure::RESULT_TIMEOUT;
    detail_ = "goal 在 " + std::to_string(budget_.timeout_s) + " s 内没有 Result";
    set_reason("RESULT_TIMEOUT");
    return conclude(TickStatus::FAILURE);
  }

  return TickStatus::RUNNING;
}

TickStatus AsyncActionNode::on_result(const ActionOutcome & outcome, const TickContext & ctx)
{
  result_deadline_set_ = false;

  if (outcome.status != ActionResultStatus::SUCCESS) {
    // 服务端说没成功 —— 直接失败，不需要后验。
    switch (outcome.status) {
      case ActionResultStatus::TIMEOUT:
        failure_ = ActionFailure::RESULT_TIMEOUT_SERVER;
        break;
      case ActionResultStatus::UNOBSERVABLE:
        failure_ = ActionFailure::RESULT_UNOBSERVABLE;
        break;
      case ActionResultStatus::COLLISION_RISK:
        failure_ = ActionFailure::RESULT_COLLISION_RISK;
        break;
      case ActionResultStatus::TF_UNAVAILABLE:
        failure_ = ActionFailure::RESULT_TF_UNAVAILABLE;
        break;
      case ActionResultStatus::PREEMPTED:
        failure_ = ActionFailure::RESULT_PREEMPTED;
        break;
      case ActionResultStatus::ABORTED:
        failure_ = ActionFailure::RESULT_REJECTED;
        break;
      case ActionResultStatus::GOAL_REJECTED:
        // 服务端在响应阶段就拒绝了 goal（没上线/队列满/参数非法）。
        // 与 `SUBMIT_REJECTED` 分开：那个是"客户端当场没发出去"，
        // 这个是"发出去了但服务端不要" —— 排查方向不同。
        failure_ = ActionFailure::SUBMIT_REJECTED;
        break;
      default:
      case ActionResultStatus::SUCCESS:
        failure_ = ActionFailure::RESULT_REJECTED;
        break;
    }
    detail_ = outcome.message.empty() ? to_string(outcome.status) : outcome.message;
    set_reason(to_string(failure_));
    return conclude(TickStatus::FAILURE);
  }

  // Result=SUCCESS 只代表"服务器认为它完成了"，**不是**任务完成。
  // 从这里进入后验阶段：等视觉事实自己说出"确实成了"。
  phase_ = Phase::AWAIT_POST_CHECK;
  post_deadline_set_ = true;
  post_deadline_s_ = ctx.now_s + budget_.post_check_window_s;
  saw_new_evidence_ = false;
  saw_stale_evidence_ = false;
  detail_ = "Result=SUCCESS，等待后验视觉事实";
  set_reason("AWAIT_POST_CHECK");
  return TickStatus::RUNNING;
}

TickStatus AsyncActionNode::await_post_check(const Blackboard & bb, const TickContext & ctx)
{
  const PostCheckResult result = post_check_(bb, ctx.now_s);

  // "这条证据是不是动作之后产生的"。
  //
  // 这是 P0 §4.7 点名的坑：如果只等"world_state 有值"，而新扫描还没回来，
  // 读到的是**上一轮**的值，于是验证的是放置之前的状态 —— 动作永远"成功"。
  const bool evidence_is_new = result.evidence.valid() &&
                               result.evidence.observed_at_s > submitted_at_s_ + kEps;

  if (evidence_is_new) {
    saw_new_evidence_ = true;
    detail_ = result.reason;

    if (result.truth == Truth::TRUE) {
      failure_ = ActionFailure::NONE;
      set_reason("");
      return conclude(TickStatus::SUCCESS);
    }
    if (result.truth == Truth::FALSE) {
      // 看清了，不合格。这是**确定**的失败，不需要等到窗口结束。
      failure_ = ActionFailure::POST_CHECK_REJECTED;
      set_reason("POST_CHECK_REJECTED");
      return conclude(TickStatus::FAILURE);
    }
    // UNKNOWN：证据不足。继续在窗口内等 —— 扫描可能还在路上。
    // **绝不**把它当成 SUCCESS。
    set_reason("POST_CHECK_UNKNOWN");
  } else if (result.evidence.valid()) {
    // 有事实，但它比本次动作还旧 —— 验的是动手之前的世界。继续等。
    saw_stale_evidence_ = true;
    if (!result.reason.empty()) {
      detail_ = result.reason;
    }
    set_reason("POST_CHECK_STALE");
  } else {
    if (!result.reason.empty()) {
      detail_ = result.reason;
    }
  }

  if (post_deadline_set_ && ctx.now_s >= post_deadline_s_ - kEps) {
    post_deadline_set_ = false;

    // 窗口到期。三种"没等到合格证据"必须分开报告：
    //   * 从没见过动作之后的证据，也没见过任何证据 -> POST_CHECK_TIMEOUT（发布者没响应）
    //   * 只见过动作之前的证据                       -> POST_CHECK_STALE（验错了时点）
    //   * 见过动作之后的证据但不足以判定             -> UNOBSERVABLE（看不清）
    // 三者对应完全不同的现场处置：查扫描链路 / 查时间戳 / 换视角。
    if (saw_new_evidence_) {
      failure_ = ActionFailure::UNOBSERVABLE;
      set_reason("UNOBSERVABLE");
    } else if (saw_stale_evidence_) {
      failure_ = ActionFailure::POST_CHECK_STALE;
      set_reason("POST_CHECK_STALE");
    } else {
      failure_ = ActionFailure::POST_CHECK_TIMEOUT;
      set_reason("POST_CHECK_TIMEOUT");
    }
    return conclude(TickStatus::FAILURE);
  }

  return TickStatus::RUNNING;
}

TickStatus AsyncActionNode::conclude(TickStatus status)
{
  phase_ = Phase::DONE;
  last_status_ = status;
  result_deadline_set_ = false;
  post_deadline_set_ = false;
  return status;
}

// ---------------------------------------------------------------------------
// halt
// ---------------------------------------------------------------------------
void AsyncActionNode::halt(Blackboard & bb)
{
  (void)bb;

  if (in_flight()) {
    // 在途 goal 必须真的取消。
    // 这是"急停能停下正在跑的动作"的唯一机制：安全分支抢占时，
    // 根选择器会 halt 掉任务子树，一路递归到这里。
    transport_->cancel(token_);
    ++cancels_sent_;
    if (failure_ == ActionFailure::NONE) {
      failure_ = ActionFailure::CANCELLED;
      set_reason("CANCELLED");
    }
  }

  phase_ = Phase::IDLE;
  last_status_ = TickStatus::FAILURE;
  result_deadline_set_ = false;
  post_deadline_set_ = false;
  token_ = GoalToken{};
  submitted_at_s_ = 0.0;
}

void AsyncActionNode::reset_per_run()
{
  failure_ = ActionFailure::NONE;
  detail_.clear();
  clear_reason();
  phase_ = Phase::IDLE;
  last_status_ = TickStatus::FAILURE;
  result_deadline_set_ = false;
  post_deadline_set_ = false;
  post_deadline_s_ = 0.0;
  submitted_at_s_ = 0.0;
  saw_new_evidence_ = false;
  saw_stale_evidence_ = false;
}
}  // namespace nvwa::mission

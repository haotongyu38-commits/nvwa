#include "nvwa_br_mission_runner/state_machine.hpp"

#include <algorithm>
#include <array>

namespace nvwa::mission
{
namespace
{
constexpr std::size_t kPhaseCount = 11;

std::size_t index_of(MissionPhase phase)
{
  return static_cast<std::size_t>(phase);
}
}  // namespace

// ---------------------------------------------------------------------------
// 迁移表
// ---------------------------------------------------------------------------
std::string phase_transition_error(MissionPhase from, MissionPhase to)
{
  // 同状态是幂等请求，允许（行为树每 tick 都会重复请求当前阶段，拒掉会刷日志）。
  if (from == to) {
    return std::string{};
  }

  // 终态：FINAL_SCORE 只能由时间到进入，进入后不再离开（除 STOPPED/急停）。
  if (from == MissionPhase::FINAL_SCORE && to != MissionPhase::STOPPED) {
    return "FINAL_SCORE_IS_TERMINAL";
  }
  if (from == MissionPhase::STOPPED && to != MissionPhase::STOPPED) {
    return "STOPPED_IS_TERMINAL";
  }

  // 任何阶段都可以因为时间到/急停进入 FINAL_SCORE / STOPPED 之外的收尾；
  // 这两个目标由状态机内部的 update_health / trigger_estop 处理，不走本表的常规路径，
  // 但这里仍然放行，避免"时间到"被表拦住。
  if (to == MissionPhase::FINAL_SCORE || to == MissionPhase::STOPPED) {
    return std::string{};
  }

  switch (from) {
    case MissionPhase::SETUP:
      // setup 之后进入取料。也允许直接 BUILD（塔料由测试/演练直接构造）。
      if (to == MissionPhase::ACQUIRE || to == MissionPhase::BUILD) {
        return std::string{};
      }
      return "SETUP_MUST_GO_TO_ACQUIRE";

    case MissionPhase::ACQUIRE:
      // 取到料之后：要么去传递区（TR/BR 交接），要么直接建塔（BR 自己上塔时）。
      if (to == MissionPhase::TRANSFER || to == MissionPhase::BUILD) {
        return std::string{};
      }
      return "ACQUIRE_MUST_GO_TO_TRANSFER_OR_BUILD";

    case MissionPhase::TRANSFER:
      // 3.4.5：交接只能在传递区。交接完就是建塔。
      if (to == MissionPhase::BUILD) {
        return std::string{};
      }
      return "TRANSFER_MUST_GO_TO_BUILD";

    case MissionPhase::BUILD:
      // 建成满足保护法则的塔 -> 资格阶段；否则继续取料。
      if (to == MissionPhase::PROTECTION_QUALIFIED || to == MissionPhase::ACQUIRE ||
          to == MissionPhase::CONTINUE_BUILD) {
        return std::string{};
      }
      return "BUILD_MUST_GO_TO_PROTECTION_OR_ACQUIRE";

    case MissionPhase::PROTECTION_QUALIFIED:
      // 3.6.3：有资格之后才去取石。也允许回去取料（继续建塔同样能加分）。
      if (to == MissionPhase::ACQUIRE_STONE || to == MissionPhase::ACQUIRE ||
          to == MissionPhase::BUILD) {
        return std::string{};
      }
      return "PROTECTION_MUST_GO_TO_STONE_OR_ACQUIRE";

    case MissionPhase::ACQUIRE_STONE:
      // 3.6.3：TR 取石后交接到 BR。
      if (to == MissionPhase::TRANSFER_STONE || to == MissionPhase::PROTECTION_QUALIFIED) {
        return std::string{};
      }
      return "ACQUIRE_STONE_MUST_GO_TO_TRANSFER_STONE";

    case MissionPhase::TRANSFER_STONE:
      // 3.6.4：交接后 BR 上 L2 放石。
      if (to == MissionPhase::PLACE_STONE) {
        return std::string{};
      }
      return "TRANSFER_STONE_MUST_GO_TO_PLACE_STONE";

    case MissionPhase::PLACE_STONE:
      // 石落位后进入加建（L2 单层分值最高）；失败则可回 PROTECTION_QUALIFIED 重试取石。
      if (to == MissionPhase::CONTINUE_BUILD || to == MissionPhase::ACQUIRE ||
          to == MissionPhase::PROTECTION_QUALIFIED) {
        return std::string{};
      }
      return "PLACE_STONE_MUST_GO_TO_CONTINUE_BUILD";

    case MissionPhase::CONTINUE_BUILD:
      // 加建阶段可以一直循环叠塔（同一阶段自循环在函数开头已放行），
      // 也可以回到取料。
      if (to == MissionPhase::ACQUIRE) {
        return std::string{};
      }
      return "CONTINUE_BUILD_MUST_GO_TO_ACQUIRE";

    case MissionPhase::FINAL_SCORE:
    case MissionPhase::STOPPED:
      // 上面已处理。
      break;
  }

  return "PHASE_TRANSITION_NOT_ALLOWED";
}

std::string health_transition_error(HealthState from, HealthState to)
{
  if (from == to) {
    return std::string{};
  }

  // TIME_UP 是终态：到点之后不会回到 OK。即便有人手动复位急停，
  // 时间也不会倒流 —— 允许离开 TIME_UP 会让"时间到了却继续做动作"成为可能。
  if (from == HealthState::TIME_UP) {
    return "TIME_UP_IS_TERMINAL";
  }

  // 任何健康状态都可以进入 TIME_UP / ESTOP（时间到与急停不受当前状态限制）。
  if (to == HealthState::TIME_UP || to == HealthState::ESTOP) {
    return std::string{};
  }

  switch (from) {
    case HealthState::OK:
      // OK -> RECOVERING 是**合法**的（有限异常恢复的入口）。
      // 这条一开始写成了拒绝，被 HealthTableTest.TransitionsAreRestricted 抓到：
      // 若真的拒绝，整个恢复机制根本无法启动，行为树只能在"不恢复"和
      // "冒充急停"之间二选一。这里显式放行。
      if (to == HealthState::RECOVERING) {
        return std::string{};
      }
      return "OK_MUST_GO_TO_RECOVERING";

    case HealthState::RECOVERING:
      // 恢复结束回到 OK；RECOVERING 自身是幂等（同状态在函数开头已放行）。
      if (to == HealthState::OK) {
        return std::string{};
      }
      return "RECOVERING_MUST_END_TO_OK";

    case HealthState::ESTOP:
      // **急停只能经人工复位进入 RECOVERING**，不能直接回 OK。
      // 理由见 state_machine.hpp 的 reset_estop() 注释。
      if (to == HealthState::RECOVERING) {
        return std::string{};
      }
      return "ESTOP_MUST_RESET_TO_RECOVERING";

    case HealthState::TIME_UP:
      break;
  }

  return "HEALTH_TRANSITION_NOT_ALLOWED";
}

// ---------------------------------------------------------------------------
// MissionStateMachine
// ---------------------------------------------------------------------------
MissionStateMachine::MissionStateMachine(const MatchClock & clock)
: clock_(clock), enter_counts_(kPhaseCount, 0)
{
  phase_entered_at_s_ = clock_.started() ? clock_.source().now_s() : 0.0;
  ++enter_counts_[index_of(phase_)];
}

void MissionStateMachine::record(const char * axis, std::string from, std::string to,
                                 std::string reason)
{
  Transition t;
  t.at_s = clock_.source().now_s();
  t.axis = axis;
  t.from = std::move(from);
  t.to = std::move(to);
  t.reason = std::move(reason);
  history_.push_back(std::move(t));
  // 只保留最近 MAX_HISTORY 条：一场比赛能攒几万条，而调试窗口只看最近几十条。
  while (history_.size() > MAX_HISTORY) {
    history_.pop_front();
  }
}

double MissionStateMachine::phase_age_s() const
{
  const double now = clock_.source().now_s();
  // 时钟回退时 now < phase_entered_at_s_，此时"这个阶段持续了多久"是不可观测的。
  // 返回 0 而不是负数：负的持续时长会让看门狗直接判定"没超时"，
  // 而真实情况是"不知道"。—— 但这里返回的是 0，仍会被当成"刚开始"，
  // 所以调用方（看门狗）必须额外查 jump_count()。
  return std::max(0.0, now - phase_entered_at_s_);
}

int MissionStateMachine::enter_count(MissionPhase phase) const
{
  const std::size_t i = index_of(phase);
  return i < enter_counts_.size() ? enter_counts_[i] : 0;
}

bool MissionStateMachine::transition_to(MissionPhase target, const GuardDecision & decision,
                                        std::string reason)
{
  // 守卫拒绝就不迁移。这是整套设计的关键：状态改变必须先拿到放行。
  if (!decision.allowed()) {
    return false;
  }

  // 已终止时不接受任何阶段迁移（除保持终态本身）。
  if (terminated() && target != MissionPhase::FINAL_SCORE &&
      target != MissionPhase::STOPPED) {
    return false;
  }

  const std::string error = phase_transition_error(phase_, target);
  if (!error.empty()) {
    // 表不允许：记下来但不迁移。记而不是静默忽略 —— "有人试图做一个非法迁移"
    // 本身就是需要被看见的信号（通常意味着行为树的判断条件写错了）。
    record("phase_blocked", std::string(to_string(phase_)), std::string(to_string(target)),
           error);
    return false;
  }

  if (phase_ == target) {
    // 幂等请求：不迁移、不记录、不增加 enter_count。
    // 但 reason 里有信息（比如"守卫放行了，但不需要变"），交由调用方决定要不要打日志。
    return false;
  }

  const std::string from = to_string(phase_);
  phase_ = target;
  phase_entered_at_s_ = clock_.source().now_s();
  ++enter_counts_[index_of(phase_)];
  record("phase", from, std::string(to_string(phase_)), std::move(reason));
  return true;
}

void MissionStateMachine::trigger_estop(std::string reason)
{
  if (health_ == HealthState::ESTOP) {
    // 已经在急停中。不重复记录，但也不"重置"任何东西 ——
    // 急停期间保持零速是行为树每 tick 的责任，不靠状态机重复盖章。
    return;
  }
  if (health_ == HealthState::TIME_UP) {
    // 时间到之后仍然可以急停（人可能还要按按钮），但 TIME_UP 不能被覆盖：
    // 覆盖会让"比赛已结束"这个事实消失。
    record("health_note", std::string(to_string(health_)), std::string(to_string(HealthState::ESTOP)),
           "急停发生在时间到之后（TIME_UP 保持，急停另记）：" + reason);
    return;
  }

  const std::string from = to_string(health_);
  health_ = HealthState::ESTOP;
  // 急停时阶段转 STOPPED：真的停了，不是"暂停一下继续"。
  const std::string phase_from = to_string(phase_);
  if (phase_ != MissionPhase::STOPPED && phase_ != MissionPhase::FINAL_SCORE) {
    phase_ = MissionPhase::STOPPED;
    phase_entered_at_s_ = clock_.source().now_s();
    ++enter_counts_[index_of(phase_)];
    record("phase", phase_from, std::string(to_string(phase_)), "急停：" + reason);
  }
  record("health", from, std::string(to_string(health_)), std::move(reason));
}

bool MissionStateMachine::reset_estop(std::string reason)
{
  if (health_ != HealthState::ESTOP) {
    return false;
  }
  const std::string from = to_string(health_);
  health_ = HealthState::RECOVERING;
  record("health", from, std::string(to_string(health_)), "人工复位急停：" + std::move(reason));
  return true;
}

bool MissionStateMachine::begin_recovery(std::string reason)
{
  if (health_ == HealthState::TIME_UP) {
    return false;
  }
  if (health_ == HealthState::RECOVERING) {
    return false;
  }
  if (health_ == HealthState::ESTOP) {
    // 急停必须先人工复位，不能自动进入恢复。
    return false;
  }
  const std::string from = to_string(health_);
  health_ = HealthState::RECOVERING;
  record("health", from, std::string(to_string(health_)), std::move(reason));
  return true;
}

bool MissionStateMachine::end_recovery(std::string reason)
{
  if (health_ != HealthState::RECOVERING) {
    return false;
  }
  const std::string from = to_string(health_);
  health_ = HealthState::OK;
  record("health", from, std::string(to_string(health_)), std::move(reason));
  return true;
}

bool MissionStateMachine::update_health()
{
  // 时间到：从 OK 或 RECOVERING 进入 TIME_UP 终态。
  // 从 ESTOP 也能进入（时间照走），但 ESTOP 的急停语义要保留在日志里。
  if (!clock_.expired()) {
    return false;
  }
  if (health_ == HealthState::TIME_UP) {
    return false;  // 已经处理过，不重复触发收尾
  }

  const std::string health_from = to_string(health_);
  const bool was_estop = health_ == HealthState::ESTOP;
  health_ = HealthState::TIME_UP;
  record("health", health_from, std::string(to_string(health_)),
         was_estop ? "比赛时间到（急停仍在生效）" : "比赛时间到");

  // 阶段转 FINAL_SCORE 以便行为树走收尾分支。急停中不覆盖 STOPPED：
  // 车真的停了比"走收尾流程"优先。
  if (!was_estop && phase_ != MissionPhase::FINAL_SCORE && phase_ != MissionPhase::STOPPED) {
    const std::string phase_from = to_string(phase_);
    phase_ = MissionPhase::FINAL_SCORE;
    phase_entered_at_s_ = clock_.source().now_s();
    ++enter_counts_[index_of(phase_)];
    record("phase", phase_from, std::string(to_string(phase_)), "比赛时间到，进入收尾");
  }
  return true;
}

void MissionStateMachine::reset()
{
  phase_ = MissionPhase::SETUP;
  health_ = HealthState::OK;
  phase_entered_at_s_ = clock_.source().now_s();
  std::fill(enter_counts_.begin(), enter_counts_.end(), 0);
  ++enter_counts_[index_of(phase_)];
  history_.clear();
}

std::string MissionStateMachine::summary() const
{
  std::string out = "phase=";
  out += to_string(phase_);
  out += " health=";
  out += to_string(health_);
  out += " remaining=";
  out += std::to_string(clock_.remaining_s());
  out += "s";
  if (clock_.jump_count() > 0) {
    // 时钟跳变必须出现在摘要里：它会让 remaining 的可信度下降，
    // 而看这个摘要的人（现场调试）需要知道。
    out += " clock_jumps=";
    out += std::to_string(clock_.jump_count());
  }
  return out;
}
}  // namespace nvwa::mission

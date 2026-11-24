// 任务状态机：阶段（`MissionPhase`）× 健康（`HealthState`）两轴。
//
// 为什么两轴而不是一个枚举
// ----------------------
// 参考项目把 `RETRY` 放进 `MissionState`，于是"正在建塔时发生重试"无法表达：
// 状态要么是 BUILD 要么是 RETRY。恢复期间阶段信息丢了，恢复完成后不知道该回哪一步，
// 只能靠行为树重新推导一遍当前该干什么 —— 而推导用的条件可能已经因为恢复动作变了。
//
// 两轴分离后：恢复期间 `phase` 保持在 BUILD 不动，`health` 变成 RECOVERING，
// 恢复结束 health 回到 OK，phase 还是 BUILD。信息无损。
//
// 守卫不可绕过
// -----------
// `transition_to()` 只接受一个 `GuardDecision`，且**只有 `allowed=true` 的才生效**。
// `GuardDecision` 的构造函数是私有的（见 domain.hpp），只能由 `GuardDecision::allow()` /
// `deny()` 产生。所以"先申请、拿到放行、再迁移"这条路是唯一可行的，
// 想让状态在守卫拒绝的情况下改变，必须先伪造一个 GuardDecision，而做不到。
#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "nvwa_br_mission_runner/clock.hpp"
#include "nvwa_br_mission_runner/domain.hpp"

namespace nvwa::mission
{
struct Transition {
  double at_s = 0.0;
  const char * axis = "phase";
  std::string from;
  std::string to;
  std::string reason;
};

std::string phase_transition_error(MissionPhase from, MissionPhase to);

std::string health_transition_error(HealthState from, HealthState to);

class MissionStateMachine
{
public:
  explicit MissionStateMachine(const MatchClock & clock);

  // ---------------------------------------------------------------- 读
  MissionPhase phase() const { return phase_; }
  HealthState health() const { return health_; }

  bool mission_active() const { return health_ == HealthState::OK; }

  bool terminated() const { return health_ == HealthState::TIME_UP; }

  const std::deque<Transition> & history() const { return history_; }

  double phase_age_s() const;

  int enter_count(MissionPhase phase) const;

  // ---------------------------------------------------------------- 阶段
  bool transition_to(MissionPhase target, const GuardDecision & decision, std::string reason);

  // ---------------------------------------------------------------- 健康
  void trigger_estop(std::string reason);

  bool reset_estop(std::string reason);

  bool begin_recovery(std::string reason);

  bool end_recovery(std::string reason);

  // ---------------------------------------------------------------- 时钟
  bool update_health();

  // ---------------------------------------------------------------- 复位
  void reset();

  // ---------------------------------------------------------------- 导出
  std::string summary() const;

private:
  void record(const char * axis, std::string from, std::string to, std::string reason);

  const MatchClock & clock_;

  MissionPhase phase_ = MissionPhase::SETUP;
  HealthState health_ = HealthState::OK;

  double phase_entered_at_s_ = 0.0;
  std::vector<int> enter_counts_;

  std::deque<Transition> history_;
  static constexpr std::size_t MAX_HISTORY = 64;
};
}  // namespace nvwa::mission

#include "nvwa_br_mission_runner/clock.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include "nvwa_facts/rules.hpp"

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// 时钟源
// ---------------------------------------------------------------------------
double SteadyClock::now_s() const
{
  using namespace std::chrono;
  // 用 steady_clock 而不是 system_clock：系统时间会被 NTP 调整、会被人工改，
  // 而"超时"必须是单调的。system_clock 跳一次就可能让一个 3 秒超时永远不到期，
  // 或者瞬间全部到期。
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// ---------------------------------------------------------------------------
// 比赛时钟
// ---------------------------------------------------------------------------
MatchClock::MatchClock(ClockSourcePtr source, double duration_s)
: source_(std::move(source)), duration_s_(duration_s)
{
  if (!source_) {
    // 允许为空会让 elapsed() 在运行期崩；没有时钟的比赛时钟本身就是配置错误。
    throw std::invalid_argument("MatchClock 需要一个时钟源");
  }
  if (!std::isfinite(duration_s_) || duration_s_ <= 0.0) {
    throw std::invalid_argument("比赛时长必须是有限正数");
  }
  set_end_reserve_s(nvwa::facts::rules::MATCH.end_release_margin_s);
}

MatchClock MatchClock::with_steady_clock(double duration_s)
{
  return MatchClock(std::make_shared<SteadyClock>(), duration_s);
}

void MatchClock::set_end_reserve_s(double value)
{
  if (!std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument("收尾余量必须是有限非负数");
  }
  // 余量不能大于等于整场时长：那会让 usable_remaining_s() 恒为 0，
  // 于是所有动作都"来不及"，比赛一开始就放弃。这是配置错误，不是运行时状况。
  if (value >= duration_s_) {
    throw std::invalid_argument("收尾余量必须小于比赛时长");
  }
  end_reserve_s_ = value;
}

double MatchClock::read_now_s() const
{
  const double now = source_->now_s();
  if (!std::isfinite(now)) {
    // 时钟返回 NaN/Inf 时不返回任何数字。上游 ReadClock 出现 NaN 通常意味着
    // 仿真时间源还没起来（/clock 未发布），此时"当前时刻"是不可观测的。
    throw std::runtime_error("时钟源返回了非有限值：" + source_->name());
  }
  if (!has_read_) {
    has_read_ = true;
    high_water_s_ = now;
    return now;
  }
  if (now < high_water_s_) {
    // 时间回退。参考项目在这里静默 max(0, ...)，于是"比赛还没开始多久"
    // 这种错误永远不会被发现。这里记下来，并**不**把 high_water 拉回去 ——
    // 拉回去会让下一次回退检测失效。
    //
    // 只统计**事件**，不统计"落后期间的读数"：时钟一旦落后，在它追平之前
    // 每次读都会满足 `now < high_water`。若每次读都 +1，jump_count 就变成
    // "落后时被读了多少次"，与"发生了几次时间重置"毫无关系，而且会无限增长。
    // 这个缺陷是 SummaryMentionsClockJumps 抓出来的。
    if (!in_jump_) {
      in_jump_ = true;
      ++jump_count_;
    }
    last_jump_s_ = high_water_s_ - now;
    last_jump_at_s_ = now;
    return now;
  }
  // 追平或超过：回退事件结束，下一次落后才算新事件。
  in_jump_ = false;
  high_water_s_ = now;
  return now;
}

void MatchClock::start()
{
  // 先把时间基线走一遍：如果时钟源本身有问题（NaN），错误应该在开赛时暴露，
  // 而不是在第一次判超时时暴露。
  started_at_s_ = read_now_s();
  started_ = true;
}

double MatchClock::elapsed_s() const
{
  if (!started_) {
    return 0.0;
  }
  const double now = read_now_s();
  // 回退时 elapsed 会变小。这里**如实返回**（可以为负的下界用 max(0,…) 夹住），
  // 但回退本身已经通过 jump_count() 暴露。夹 0 只是防止 elapsed 出现负数，
  // 不代表"时间没退"。
  return std::max(0.0, now - started_at_s_);
}

double MatchClock::remaining_s() const
{
  if (!started_) {
    return duration_s_;
  }
  return std::max(0.0, duration_s_ - elapsed_s());
}

double MatchClock::usable_remaining_s() const
{
  return std::max(0.0, remaining_s() - end_reserve_s_);
}

bool MatchClock::affordable(const ActionBudget & budget) const
{
  if (!started_) {
    // 未开赛时不做时间判断：setup 阶段（4.1.1 的 60 秒）不属于比赛时间，
    // 用比赛时钟去卡 setup 动作是错的。
    return true;
  }
  // 负预算视为配置错误，直接拒绝（而不是让它恒真）。
  if (budget.timeout_s < 0.0 || budget.post_check_window_s < 0.0) {
    return false;
  }
  return usable_remaining_s() >= budget.total_s();
}

// ---------------------------------------------------------------------------
// Deadline
// ---------------------------------------------------------------------------
Deadline::Deadline(double now_s, double timeout_s)
: started_at_s_(now_s), timeout_s_(timeout_s)
{
}

double Deadline::fraction(double now_s) const
{
  if (!(timeout_s_ > 0.0)) {
    return 1.0;
  }
  return std::clamp(elapsed_s(now_s) / timeout_s_, 0.0, 1.0);
}
}  // namespace nvwa::mission

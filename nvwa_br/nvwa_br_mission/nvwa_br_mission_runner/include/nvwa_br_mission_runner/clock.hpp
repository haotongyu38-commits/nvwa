// 可注入时钟与比赛时钟。
//
// 为什么单独一层
// --------------
// "超时"是任务层最重要也最难测的一类判据。如果直接调用 `std::chrono::steady_clock`，
// 那"超时"就只能靠真的等（sleep）来测 —— 一个 30 秒超时的测试要跑 30 秒，
// 于是没人跑，于是超时逻辑上线后第一次被验证是在赛场上。
//
// 所以时间一律从 `ClockSource` 取。测试塞假时钟，一秒内跑完 180 秒比赛；
// 实机塞 steady_clock；仿真 `use_sim_time` 时塞 ROS 时钟（由 ROS 侧适配，本层不依赖 rclcpp）。
#pragma once

#include <cstdint>
#include <memory>
#include <string>

// ActionBudget 是 affordable() 的实参，需要完整类型；domain.hpp 本身不依赖本头文件，
// 不会形成循环包含。
#include "nvwa_br_mission_runner/domain.hpp"

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// 时钟源
// ---------------------------------------------------------------------------
class ClockSource
{
public:
  virtual ~ClockSource() = default;
  virtual double now_s() const = 0;

  virtual bool is_jumpable() const { return false; }

  virtual std::string name() const { return "clock"; }
};

using ClockSourcePtr = std::shared_ptr<const ClockSource>;

class SteadyClock final : public ClockSource
{
public:
  double now_s() const override;
  std::string name() const override { return "steady"; }
};

class ManualClock final : public ClockSource
{
public:
  explicit ManualClock(double start_s = 0.0) : now_s_(start_s) {}

  double now_s() const override { return now_s_; }
  bool is_jumpable() const override { return true; }
  std::string name() const override { return "manual"; }

  void advance(double dt) { now_s_ += dt; }
  void set(double now_s) { now_s_ = now_s; }

private:
  double now_s_ = 0.0;
};

// ---------------------------------------------------------------------------
// 比赛时钟
// ---------------------------------------------------------------------------
class MatchClock
{
public:
  MatchClock(ClockSourcePtr source, double duration_s);

  static MatchClock with_steady_clock(double duration_s);

  void start();

  bool started() const { return started_; }

  double elapsed_s() const;

  double remaining_s() const;

  double usable_remaining_s() const;

  bool expired() const { return remaining_s() <= 0.0; }

  bool affordable(const ActionBudget & budget) const;

  double duration_s() const { return duration_s_; }

  double end_reserve_s() const { return end_reserve_s_; }
  void set_end_reserve_s(double value);

  std::uint64_t jump_count() const { return jump_count_; }

  double last_jump_s() const { return last_jump_s_; }

  double last_jump_at_s() const { return last_jump_at_s_; }

  const ClockSource & source() const { return *source_; }

private:
  double read_now_s() const;

  ClockSourcePtr source_;
  double duration_s_ = 0.0;
  double end_reserve_s_ = 0.0;

  bool started_ = false;
  double started_at_s_ = 0.0;

  mutable double high_water_s_ = 0.0;
  mutable bool has_read_ = false;
  mutable std::uint64_t jump_count_ = 0;
  mutable double last_jump_s_ = 0.0;
  mutable double last_jump_at_s_ = 0.0;
  mutable bool in_jump_ = false;
};

// ---------------------------------------------------------------------------
// 时间预算
// ---------------------------------------------------------------------------
class Deadline
{
public:
  Deadline(double now_s, double timeout_s);

  double started_at_s() const { return started_at_s_; }
  double timeout_s() const { return timeout_s_; }
  double deadline_s() const { return started_at_s_ + timeout_s_; }

  bool expired(double now_s) const { return now_s >= deadline_s(); }

  double remaining_s(double now_s) const { return deadline_s() - now_s; }

  double elapsed_s(double now_s) const { return now_s - started_at_s_; }

  double fraction(double now_s) const;

private:
  double started_at_s_ = 0.0;
  double timeout_s_ = 0.0;
};
}  // namespace nvwa::mission

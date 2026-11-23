#include "nvwa_event_manager/event_interrupt_manager.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa::mission
{
namespace
{
bool finite(double value)
{
  return std::isfinite(value);
}

int priority_rank(EventPriority priority)
{
  return static_cast<int>(priority);
}
}  // namespace

const char * to_string(MissionState state)
{
  switch (state) {
    case MissionState::kRunning:
      return "RUNNING";
    case MissionState::kPreemptRequested:
      return "PREEMPT_REQUESTED";
    case MissionState::kCancelling:
      return "CANCELLING";
    case MissionState::kInterrupted:
      return "INTERRUPTED";
    case MissionState::kResuming:
      return "RESUMING";
  }
  return "UNKNOWN";
}

const char * to_string(EventPriority priority)
{
  switch (priority) {
    case EventPriority::kLow:
      return "LOW";
    case EventPriority::kNormal:
      return "NORMAL";
    case EventPriority::kHigh:
      return "HIGH";
    case EventPriority::kCritical:
      return "CRITICAL";
  }
  return "UNKNOWN";
}

const char * to_string(SubmitStatus status)
{
  switch (status) {
    case SubmitStatus::kQueued:
      return "QUEUED";
    case SubmitStatus::kConfirmed:
      return "CONFIRMED";
    case SubmitStatus::kDuplicate:
      return "DUPLICATE";
    case SubmitStatus::kCoolingDown:
      return "COOLING_DOWN";
    case SubmitStatus::kPriorityCapped:
      return "PRIORITY_CAPPED";
    case SubmitStatus::kInvalid:
      return "INVALID";
  }
  return "UNKNOWN";
}

EventInterruptManager::EventInterruptManager(SchedulerConfig config)
: config_(config) {}

bool EventInterruptManager::valid_signal(const EventSignal & signal)
{
  if (signal.code.empty()) {
    return false;
  }
  if (!finite(signal.stamp_s)) {
    return false;
  }
  if (signal.confidence < 0.0 || signal.confidence > 1.0) {
    return false;
  }
  return true;
}

bool EventInterruptManager::within_dedupe(const KeyState & key_state, double now_s) const
{
  if (!finite(key_state.last_seen_s)) {
    return false;
  }
  return (now_s - key_state.last_seen_s) < config_.dedupe_window_s;
}

bool EventInterruptManager::is_stale(const KeyState & key_state, double now_s) const
{
  if (!finite(key_state.last_seen_s)) {
    return false;
  }
  return (now_s - key_state.last_seen_s) > config_.stale_window_s;
}

bool EventInterruptManager::within_cooldown(const KeyState & key_state, double now_s) const
{
  if (!finite(key_state.last_handled_s)) {
    return false;
  }
  return (now_s - key_state.last_handled_s) < config_.cooldown_s;
}

void EventInterruptManager::remember_handled(const std::string & key, double now_s)
{
  keys_[key].last_handled_s = now_s;
}

void EventInterruptManager::prune_stale(double now_s)
{
  // 滞回计数不无限累积：超过去重窗口没有新帧就归零，避免"三分钟前的两帧 + 今天一帧"
  // 凑成连续 3 帧（这类幽灵触发在现场极难复现）。
  for (auto & entry : keys_) {
    KeyState & key_state = entry.second;
    if (is_stale(key_state, now_s)) {
      key_state.consecutive_frames = 0;
    }
  }
}

SubmitResult EventInterruptManager::submit(const EventSignal & signal, double now_s)
{
  SubmitResult result;
  result.required_frames = config_.hysteresis_frames;
  if (!valid_signal(signal) || !finite(now_s)) {
    result.status = SubmitStatus::kInvalid;
    return result;
  }

  // 优先级上限：安全类事件也不许越过配置的上限随意抢占 —— 允许"上报但不抢占"，
  // 由上层决定是否升级为急停（那是 safety 通道的职责，不是事件调度器的）。
  if (priority_rank(signal.priority) > priority_rank(config_.max_priority)) {
    result.status = SubmitStatus::kPriorityCapped;
    return result;
  }

  const std::string key = signal.key.empty() ? signal.code : signal.key;
  KeyState & key_state = keys_[key];

  // 单键过期检查放在 submit 里（O(log n)），而不是只靠 tick 里的全表 prune：
  // 否则"很久以前的 2 帧 + 现在 1 帧"会在 submit 路径上凑成确认。
  // 注意用**过期窗口**而不是去重窗口：去重窗口比帧间隔还小，用它当过期判据会把
  // 正常的连续帧也清零（这个坑真踩过，测试直接红）。
  if (is_stale(key_state, now_s)) {
    key_state.consecutive_frames = 0;
  }

  if (within_cooldown(key_state, now_s)) {
    result.status = SubmitStatus::kCoolingDown;
    result.observed_frames = key_state.consecutive_frames;
    return result;
  }

  // 已经确认过、还在去重窗口内：不重复入队，也不继续加帧
  if (key_state.consecutive_frames >= config_.hysteresis_frames &&
    within_dedupe(key_state, now_s))
  {
    key_state.last_seen_s = now_s;
    result.status = SubmitStatus::kDuplicate;
    result.observed_frames = key_state.consecutive_frames;
    return result;
  }

  if (within_dedupe(key_state, now_s)) {
    // 窗口内重复上报同一 key：同一帧的"回声"，只更新最后见到的时间
    key_state.last_seen_s = now_s;
    result.status = SubmitStatus::kDuplicate;
    result.observed_frames = key_state.consecutive_frames;
    return result;
  }

  key_state.consecutive_frames += 1;
  key_state.last_seen_s = now_s;
  if (!finite(key_state.first_seen_s)) {
    key_state.first_seen_s = now_s;
  }
  result.observed_frames = key_state.consecutive_frames;

  if (key_state.consecutive_frames < config_.hysteresis_frames) {
    result.status = SubmitStatus::kQueued;
    return result;
  }

  // 达到门限：进入待处理队列（队满时按优先级淘汰最低的一条，而不是把新事件丢掉）
  EventSignal queued = signal;
  queued.key = key;
  if (pending_.size() >= config_.max_pending) {
    auto weakest = std::min_element(
      pending_.begin(), pending_.end(),
      [](const EventSignal & lhs, const EventSignal & rhs) {
        return priority_rank(lhs.priority) < priority_rank(rhs.priority);
      });
    if (weakest != pending_.end() &&
      priority_rank(weakest->priority) < priority_rank(queued.priority))
    {
      pending_.erase(weakest);
    } else {
      result.status = SubmitStatus::kQueued;  // 队满且不如队内最低优先级：只记帧数，不入队
      result.observed_frames = key_state.consecutive_frames;
      return result;
    }
  }
  pending_.push_back(queued);
  result.status = SubmitStatus::kConfirmed;
  return result;
}

bool EventInterruptManager::tick(double now_s)
{
  if (state_ != MissionState::kRunning) {
    return false;
  }
  if (pending_.empty()) {
    return false;
  }
  prune_stale(now_s);

  auto best = std::max_element(
    pending_.begin(), pending_.end(),
    [](const EventSignal & lhs, const EventSignal & rhs) {
      return priority_rank(lhs.priority) < priority_rank(rhs.priority);
    });
  active_event_ = *best;
  pending_.erase(best);
  interrupted_state_ = current_state_;
  preempt_requested_at_s_ = now_s;
  state_ = MissionState::kPreemptRequested;
  return true;
}

bool EventInterruptManager::begin_cancelling(double now_s)
{
  (void)now_s;
  if (state_ != MissionState::kPreemptRequested) {
    return false;
  }
  state_ = MissionState::kCancelling;
  return true;
}

bool EventInterruptManager::finish_cancelling(double now_s)
{
  (void)now_s;
  if (state_ != MissionState::kCancelling) {
    return false;
  }
  state_ = MissionState::kInterrupted;
  return true;
}

bool EventInterruptManager::begin_resuming(double now_s)
{
  (void)now_s;
  if (state_ != MissionState::kInterrupted) {
    return false;
  }
  state_ = MissionState::kResuming;
  return true;
}

bool EventInterruptManager::finish_resuming(double now_s)
{
  if (state_ != MissionState::kResuming) {
    return false;
  }
  if (active_event_.has_value()) {
    remember_handled(active_event_->key, now_s);
    keys_[active_event_->key].consecutive_frames = 0;
  }
  active_event_.reset();
  preempt_requested_at_s_ = std::numeric_limits<double>::quiet_NaN();
  state_ = MissionState::kRunning;
  return true;
}

std::vector<EventSignal> EventInterruptManager::drain_pending(std::size_t max_count)
{
  std::vector<EventSignal> drained;
  while (!pending_.empty() && drained.size() < max_count) {
    auto best = std::max_element(
      pending_.begin(), pending_.end(),
      [](const EventSignal & lhs, const EventSignal & rhs) {
        return priority_rank(lhs.priority) < priority_rank(rhs.priority);
      });
    drained.push_back(*best);
    pending_.erase(best);
  }
  return drained;
}
}  // namespace nvwa::mission

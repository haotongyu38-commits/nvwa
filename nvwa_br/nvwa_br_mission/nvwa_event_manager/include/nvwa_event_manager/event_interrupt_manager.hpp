// 事件中断调度器：像 STM32 中断那样"立刻响应"，但绝不像中断那样"在回调里阻塞"。
//
// 设计约束（工作书 §7 / AGENTS.md）
// --------------------------------
// 1. **回调只入队**：`submit()` 只做验证 + 计数 + 标记，复杂度 O(1)，不等待任何外部动作。
//    真正的抢占由调度器在 tick 里推进状态机完成。
// 2. **状态机**：RUNNING → PREEMPT_REQUESTED → CANCELLING → INTERRUPTED → RESUMING → RUNNING。
//    每个箭头都由调用方显式触发，调度器不"猜"外部动作是否完成。
// 3. **四道保护**：
//    * 去重窗口（dedupe_window_s）：同一 key 在窗口内重复上报只算一次；
//    * 滞回（hysteresis_frames）：连续 N 帧确认，防止单帧噪声触发抢占；
//    * 修复冷却（cooldown_s）：同一 key 修复后一段时间内不再抢占（防止抖动循环）；
//    * 优先级上限（max_priority）：超过上限的事件不许抢占，只记录。
// 4. **恢复只恢复逻辑状态**：`LogicalState` 里**没有**速度、没有路径、没有机械臂轨迹 ——
//    这类东西在恢复时必须重新测量/重新规划，不许回放缓存。这是类型层面的约束，
//    不是口号：想回放也没有字段可填。
#pragma once

#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace nvwa::mission
{
/// 任务执行状态机。顺序即允许的迁移方向。
enum class MissionState
{
  kRunning = 0,
  kPreemptRequested = 1,
  kCancelling = 2,
  kInterrupted = 3,
  kResuming = 4,
};

const char * to_string(MissionState state);

/// 事件优先级。数值越大越急。
enum class EventPriority : int
{
  kLow = 0,       // 提示性（例如"置信度偏低"）
  kNormal = 1,    // 常规（例如"槽位占用变化"）
  kHigh = 2,      // 需要打断当前步骤（例如"塔倾倒风险"）
  kCritical = 3,  // 安全类（急停/碰撞）
};

const char * to_string(EventPriority priority);

/// 一条事件信号（来自感知/世界模型）。
struct EventSignal
{
  std::string code;        // 稳定事件码，例如 TOWER_LEANING / TOP_FACE_MISMATCH
  std::string key;         // 去重键：同一物体同类事件用同一个 key
  EventPriority priority = EventPriority::kNormal;
  double stamp_s = std::numeric_limits<double>::quiet_NaN();
  double confidence = 0.0;  // 必须由残差导出，不许手填
  std::string detail;
};

/// 提交结果：调用方据此决定是否记日志，**不依赖**它做控制流。
enum class SubmitStatus
{
  kQueued = 0,           // 进入滞回计数
  kConfirmed = 1,        // 达到滞回门限，成为可抢占候选
  kDuplicate = 2,        // 去重窗口内重复
  kCoolingDown = 3,      // 修复冷却中
  kPriorityCapped = 4,   // 超过优先级上限
  kInvalid = 5,          // 字段非法（空 code、时间戳非有限、confidence 越界）
};

const char * to_string(SubmitStatus status);

/// **恢复时唯一允许携带的东西**：任务目标与逻辑状态。
///
/// 故意不提供 cmd_vel / path / trajectory 字段：
/// 恢复时速度要重算、路径要重规划、机械臂轨迹要重生成 —— 回放缓存等于拿旧场景的动作
/// 去操作新场景，是这类系统里最典型的事故来源。
struct LogicalState
{
  std::string current_goal_id;
  std::string target_tower_id;      // tower_site_NN
  int step_index = 0;
  std::map<std::string, std::string> fact_slots;  // 槽位 -> 状态（例如 "transfer:A" -> "OCCUPIED"）
};

struct SchedulerConfig
{
  int hysteresis_frames = 3;        // 连续 N 帧确认
  double dedupe_window_s = 0.05;    // 去重窗口：同一帧的回声（< 相机帧间隔）
  double stale_window_s = 0.50;     // 过期窗口：超过这个间隔没新帧，连续计数归零
  double cooldown_s = 5.0;          // 修复冷却
  EventPriority max_priority = EventPriority::kHigh;  // 超过这个优先级不许抢占
  std::size_t max_pending = 16;     // 队列上限（超出丢最低优先级，防内存失控）
};

struct SubmitResult
{
  SubmitStatus status = SubmitStatus::kInvalid;
  int observed_frames = 0;    // 该 key 当前连续帧数
  int required_frames = 0;    // 需要的帧数（= hysteresis_frames）
};

class EventInterruptManager
{
public:
  explicit EventInterruptManager(SchedulerConfig config = SchedulerConfig{});

  /// 回调里唯一该做的事：验证 + 入队 + 计数。**不阻塞、不调用外部动作。**
  SubmitResult submit(const EventSignal & signal, double now_s);

  /// 调度器周期调用：把"已确认"的候选变成一次抢占请求（只迁移状态，不做动作）。
  /// 返回 true 表示本次 tick 触发了 RUNNING -> PREEMPT_REQUESTED。
  bool tick(double now_s);

  MissionState state() const { return state_; }

  /// PREEMPT_REQUESTED -> CANCELLING：调用方已开始取消当前动作（Nav2 cancel / 动作中止）。
  bool begin_cancelling(double now_s);

  /// CANCELLING -> INTERRUPTED：取消已确认完成。此时此刻当前动作**确实停了**。
  bool finish_cancelling(double now_s);

  /// INTERRUPTED -> RESUMING：开始恢复规划（重新测量、重新规划）。
  bool begin_resuming(double now_s);

  /// RESUMING -> RUNNING：恢复完成，并给该 key 记一次修复冷却。
  bool finish_resuming(double now_s);

  /// 抢占发生时被冻结的逻辑状态（恢复时用它，但**不是**回放动作）。
  const LogicalState & interrupted_state() const { return interrupted_state_; }

  void set_logical_state(const LogicalState & state) { current_state_ = state; }

  /// 取走待处理事件（按优先级从高到低、同优先级按先来先到）。
  std::vector<EventSignal> drain_pending(std::size_t max_count = 1);

  std::size_t pending_count() const { return pending_.size(); }

  /// 当前被抢占/恢复的事件（便于日志与行为树查询）。
  std::optional<EventSignal> active_event() const { return active_event_; }

  const SchedulerConfig & config() const { return config_; }

private:
  struct KeyState
  {
    int consecutive_frames = 0;
    double first_seen_s = std::numeric_limits<double>::quiet_NaN();
    double last_seen_s = std::numeric_limits<double>::quiet_NaN();
    double last_handled_s = std::numeric_limits<double>::quiet_NaN();
  };

  bool within_dedupe(const KeyState & key_state, double now_s) const;
  bool is_stale(const KeyState & key_state, double now_s) const;
  bool within_cooldown(const KeyState & key_state, double now_s) const;
  void remember_handled(const std::string & key, double now_s);
  void prune_stale(double now_s);
  static bool valid_signal(const EventSignal & signal);

  SchedulerConfig config_;
  MissionState state_ = MissionState::kRunning;
  std::map<std::string, KeyState> keys_;
  std::vector<EventSignal> pending_;
  std::optional<EventSignal> active_event_;
  LogicalState current_state_;
  LogicalState interrupted_state_;
  double preempt_requested_at_s_ = std::numeric_limits<double>::quiet_NaN();
};
}  // namespace nvwa::mission

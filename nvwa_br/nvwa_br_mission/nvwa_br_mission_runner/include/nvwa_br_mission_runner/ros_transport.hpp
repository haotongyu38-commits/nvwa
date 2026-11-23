// 基于 rclcpp_action 的动作传输层。
//
// 这一层刻意做到最薄：它只做四件事 —— 把 `ActionRequest` 变成 goal、把 Result
// 变成 `ActionOutcome`、把 cancel 转发出去、把结果放进一个线程安全的队列。
// 所有判断（要不要成功、超时怎么办、后验是否合格）都在纯 C++ 层。
//
// 为什么 token 要本地映射而不能放进 goal
// --------------------------------------
// goal 字段是 `nvwa_interfaces` 定义的，任务层**不修改**视觉侧的消息
// （P0 §7 第 1 条）。所以 token 不随 goal 传输，而是保存在本类的映射表里：
// 提交时记录 token，回答调用的 lambda 捕获 token，结果回调带着 token 入队。
// 回调捕获而不是"事后按 goal id 反查"更直接 —— 反查表在取消/超时后就会失效。
#pragma once

#include <chrono>
#include <deque>
#include <memory>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "nvwa_interfaces/action/align_to_target.hpp"
#include "nvwa_interfaces/action/place_layer.hpp"
#include "nvwa_br_mission_runner/action_node.hpp"

namespace nvwa::mission
{
using AlignAction = nvwa_interfaces::action::AlignToTarget;
using PlaceAction = nvwa_interfaces::action::PlaceLayer;

class RosActionTransport final : public ActionTransport
{
public:
  RosActionTransport(rclcpp::Node & node, std::string align_action = "/nuwa/align_to_target",
                     std::string place_action = "/nuwa/place_layer");

  // ---------------------------------------------------------------- ActionTransport
  bool submit(const ActionRequest & request, const GoalToken & token) override;

  enum class CancelDisposition : std::uint8_t {
    NOTHING = 0,
    SEND_NOW = 1,
    SEND_ON_ACCEPT = 2,
  };

  static CancelDisposition plan_cancel(bool found, bool terminal, bool has_handle);

  void cancel(const GoalToken & token) override;
  std::optional<ActionOutcome> poll() override;

  // ---------------------------------------------------------------- 诊断
  bool servers_ready() const;

  bool wait_for_servers(std::chrono::milliseconds timeout);

  std::size_t in_flight() const;

  std::size_t handles_ready() const;

  std::uint64_t rejected_goals() const;

private:
  struct InflightEntry
  {
    GoalToken token;
    rclcpp_action::ClientGoalHandle<AlignAction>::SharedPtr align;
    rclcpp_action::ClientGoalHandle<PlaceAction>::SharedPtr place;
    bool cancel_requested = false;
  };

  void push(ActionOutcome outcome);
  void forget(const GoalToken & token);
  bool has(const GoalToken & token) const;

  bool submit_align(const ActionRequest & request, const GoalToken & token);
  bool submit_place(const ActionRequest & request, const GoalToken & token);

  rclcpp::Node & node_;

  rclcpp_action::Client<AlignAction>::SharedPtr align_client_;
  rclcpp_action::Client<PlaceAction>::SharedPtr place_client_;

  mutable std::mutex mutex_;
  std::deque<ActionOutcome> results_;

  std::vector<InflightEntry> inflight_;

  std::uint64_t rejected_goals_ = 0;
};
}  // namespace nvwa::mission

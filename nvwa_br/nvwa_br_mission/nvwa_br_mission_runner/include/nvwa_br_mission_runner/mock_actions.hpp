// Mock Action server：让任务层在**没有真实底盘/机械臂**的情况下被完整驱动。
//
// 为什么必须有它
// -------------
// `AlignToTarget.action` 只有定义、没有实现（P0 §5：`grep -rn "rclcpp_action"
// src/` 在 P0 时无任何命中）。没有 server，`AsyncActionNode` 的四个阶段
// 一个都走不到，P4 的 BuildTower 闭环也无从验证。
//
// 接口与真实实现**完全一致**（同一份 .action 定义），所以 P7 换成真实 server
// 时任务层零改动。这也是它唯一需要保证的事。
//
// 它故意提供"坏"行为（超时/失败/中止/拒绝），因为那些才是任务层真正要处理的；
// 一个永远成功的 mock 只能证明"顺利时能跑"。
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "nvwa_br_mission_runner/ros_transport.hpp"

namespace nvwa::mission
{
class MockActions final : public rclcpp::Node
{
public:
  enum class Mode {
    SUCCEED,
    FAIL,
    ABORT,
    NO_RESPONSE,
    REJECT,
  };

  struct Behaviour
  {
    Mode mode = Mode::SUCCEED;
    double delay_s = 0.05;
    std::uint8_t fail_status = 1;
    bool honor_cancel = true;
  };

  explicit MockActions(
    const Behaviour & behaviour, std::string node_name = "nuwa_mock_actions",
    std::string align_action = "/nuwa/align_to_target",
    std::string place_action = "/nuwa/place_layer",
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});

  void set_behaviour(const Behaviour & behaviour);
  Behaviour behaviour() const;

  std::uint64_t goals_seen() const;
  std::uint64_t goals_accepted() const;
  std::uint64_t goals_rejected() const;
  std::uint64_t cancels_requested() const;
  std::uint64_t results_sent() const;

  struct Counters
  {
    std::uint64_t goals_seen = 0;
    std::uint64_t goals_accepted = 0;
    std::uint64_t goals_rejected = 0;
    std::uint64_t cancels_requested = 0;
    std::uint64_t results_sent = 0;
  };

private:
  rclcpp_action::Server<AlignAction>::SharedPtr align_server_;
  rclcpp_action::Server<PlaceAction>::SharedPtr place_server_;

  mutable std::mutex mutex_;
  Behaviour behaviour_;
  std::shared_ptr<Counters> counters_ = std::make_shared<Counters>();

  std::vector<rclcpp::TimerBase::SharedPtr> timers_;

  std::vector<std::shared_ptr<void>> parked_goals_;
};
}  // namespace nvwa::mission

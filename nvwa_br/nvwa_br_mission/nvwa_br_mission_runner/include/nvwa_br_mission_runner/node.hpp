// Blackboard 的 ROS 适配节点。
//
// 这一层刻意做得**很薄**：订阅三个视觉事实话题，把消息翻译成纯结构体，
// 交给 `Blackboard::ingest_*`。所有判定（新鲜度、三值、排序）都在纯 C++ 层，
// 因此可以用普通 gtest 覆盖；这里只剩"话题名对不对""回调有没有接上"这类
// 接线问题，靠一个集成测试覆盖。
//
// 它**不发布**任何东西，也**不订阅**速度话题 —— 任务层在 P2 阶段只读不写。
#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "nvwa_interfaces/msg/layer_alignment.hpp"
#include "nvwa_interfaces/msg/slot_record_array.hpp"
#include "nvwa_interfaces/msg/tower_array.hpp"
#include "nvwa_br_mission_runner/blackboard.hpp"
#include "nvwa_br_mission_runner/clock.hpp"

namespace nvwa::mission
{
class RosClockSource final : public ClockSource
{
public:
  explicit RosClockSource(rclcpp::Clock::SharedPtr clock) : clock_(std::move(clock)) {}

  double now_s() const override;
  bool is_jumpable() const override { return true; }
  std::string name() const override { return "ros"; }

private:
  rclcpp::Clock::SharedPtr clock_;
};

// ---------------------------------------------------------------------------
// 节点
// ---------------------------------------------------------------------------
class MissionBlackboardNode : public rclcpp::Node
{
public:
  using BlackboardPtr = std::shared_ptr<Blackboard>;

  explicit MissionBlackboardNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions{},
    BlackboardPtr blackboard = nullptr);

  const Blackboard & blackboard() const { return *blackboard_; }
  BlackboardPtr blackboard_ptr() const { return blackboard_; }

  ClockSourcePtr clock_source() const { return clock_source_; }

  void log_summary() const;

private:
  void on_world_state(const nvwa_interfaces::msg::SlotRecordArray::ConstSharedPtr & message);
  void on_towers(const nvwa_interfaces::msg::TowerArray::ConstSharedPtr & message);
  void on_alignment(const nvwa_interfaces::msg::LayerAlignment::ConstSharedPtr & message);

  BlackboardPtr blackboard_;
  ClockSourcePtr clock_source_;

  rclcpp::Subscription<nvwa_interfaces::msg::SlotRecordArray>::SharedPtr world_state_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::TowerArray>::SharedPtr tower_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::LayerAlignment>::SharedPtr alignment_sub_;

  rclcpp::TimerBase::SharedPtr report_timer_;
};
}  // namespace nvwa::mission

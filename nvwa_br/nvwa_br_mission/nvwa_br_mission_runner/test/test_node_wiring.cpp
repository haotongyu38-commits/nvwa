// 接线测试：起节点 + 真的发消息。
//
// 这一组**只**验证接线，不验证语义（语义在 test_fact / test_blackboard 里，
// 那些是纯 C++、毫秒级、无中间件）。这里存在的唯一理由：
// 纯逻辑测试永远发现不了"话题名拼错一个字母"——那时订阅安静地什么也不收到，
// 而所有单元测试全绿。
//
// 因此这里也必须覆盖**反向**：发到错误的话题名时黑板不应该收到。
// 没有反向断言的话，这个测试对"话题名对不对"其实没有约束力。
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "nvwa_interfaces/msg/layer_alignment.hpp"
#include "nvwa_interfaces/msg/slot_record_array.hpp"
#include "nvwa_interfaces/msg/tower_array.hpp"
#include "nvwa_br_mission_runner/node.hpp"

namespace nmr = nvwa::mission;

namespace
{
class RosFixture : public ::testing::Environment
{
public:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  void TearDown() override
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

// 注册成全局环境，保证所有用例共享一次 init/shutdown。
// 不这么做的话，每个 TEST 各 init/shutdown 会在 DDS 上留下僵尸参与者。
[[maybe_unused]] const auto * g_ros_env = ::testing::AddGlobalTestEnvironment(new RosFixture());

template <typename Predicate>
bool spin_until(rclcpp::executors::SingleThreadedExecutor & executor,
                std::chrono::milliseconds timeout, Predicate predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(20));
    if (predicate()) {
      return true;
    }
  }
  // 最后再试一次：谓词恰好在超时那一刻成立的情况不该判失败。
  executor.spin_some(std::chrono::milliseconds(20));
  return predicate();
}

constexpr auto kWait = std::chrono::milliseconds(4000);
}  // namespace

// ---------------------------------------------------------------------------
// 正向：默认话题名能收到
// ---------------------------------------------------------------------------
TEST(NodeWiringTest, WorldStateSubscriptionReceives)
{
  auto blackboard = std::make_shared<nmr::Blackboard>();
  auto node = std::make_shared<nmr::MissionBlackboardNode>(rclcpp::NodeOptions{}, blackboard);
  auto publisher_node = std::make_shared<rclcpp::Node>("wiring_world_state_pub");

  auto publisher = publisher_node->create_publisher<nvwa_interfaces::msg::SlotRecordArray>(
    "/nuwa/vision/world_state", 10);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(publisher_node);

  nvwa_interfaces::msg::SlotRecordArray message;
  message.header.stamp = node->get_clock()->now();
  message.header.frame_id = "base_link";
  nvwa_interfaces::msg::SlotRecord record;
  record.header = message.header;
  record.group = "tower";
  record.slot_id = "wiring_slot";
  record.state = "EMPTY";
  record.confidence = 0.9F;
  record.source_level = 0;
  record.ttl_s = 5.0;
  record.observed_at_s = node->get_clock()->now().seconds();
  message.items.push_back(record);

  publisher->publish(message);

  EXPECT_TRUE(spin_until(executor, kWait,
                         [&] { return blackboard->slot("wiring_slot") != nullptr; }))
    << "话题名 /nuwa/vision/world_state 上没有收到消息——"
       "很可能是订阅名与视觉侧发布名不一致";

  const auto * stored = blackboard->slot("wiring_slot");
  ASSERT_NE(stored, nullptr);
  EXPECT_EQ(stored->state, "EMPTY");
  // 默认策略下这条事实应该是可用的（刚发布、置信度 0.9、来源 L0）。
  EXPECT_EQ(blackboard->slot_truth("wiring_slot", {"EMPTY"}, node->get_clock()->now().seconds()),
            nmr::Truth::TRUE);
}

TEST(NodeWiringTest, TowerSubscriptionReceives)
{
  auto blackboard = std::make_shared<nmr::Blackboard>();
  auto node = std::make_shared<nmr::MissionBlackboardNode>(rclcpp::NodeOptions{}, blackboard);
  auto publisher_node = std::make_shared<rclcpp::Node>("wiring_tower_pub");

  auto publisher = publisher_node->create_publisher<nvwa_interfaces::msg::TowerArray>(
    "/nuwa/vision/towers", 10);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(publisher_node);

  nvwa_interfaces::msg::TowerArray message;
  message.header.stamp = node->get_clock()->now();
  message.header.frame_id = "base_link";
  nvwa_interfaces::msg::Tower item;
  item.header = message.header;
  item.slot_id = "wiring_tower";
  item.level = "L1";
  item.is_public_build_zone = true;
  item.state = 4;
  item.confidence = 0.9F;
  item.source_level = 0;
  item.layers = {"BOX", "BOX", "TOP"};
  item.structurally_complete = true;
  item.alignment_verified = true;
  item.alignment_precise = true;
  item.top_face = 1;
  message.items.push_back(item);

  publisher->publish(message);

  EXPECT_TRUE(spin_until(executor, kWait,
                         [&] { return blackboard->tower("wiring_tower") != nullptr; }))
    << "话题名 /nuwa/vision/towers 上没有收到消息";

  const auto site = blackboard->tower_site("wiring_tower", node->get_clock()->now().seconds());
  ASSERT_TRUE(site.has_value());
  EXPECT_EQ(site->zone, nmr::Zone::L1_PUBLIC);
  EXPECT_EQ(site->layers, 3);
}

TEST(NodeWiringTest, AlignmentSubscriptionReceives)
{
  auto blackboard = std::make_shared<nmr::Blackboard>();
  auto node = std::make_shared<nmr::MissionBlackboardNode>(rclcpp::NodeOptions{}, blackboard);
  auto publisher_node = std::make_shared<rclcpp::Node>("wiring_alignment_pub");

  auto publisher = publisher_node->create_publisher<nvwa_interfaces::msg::LayerAlignment>(
    "/nuwa/vision/layer_alignment", 10);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(publisher_node);

  nvwa_interfaces::msg::LayerAlignment message;
  message.header.stamp = node->get_clock()->now();
  message.header.frame_id = "base_link";
  message.tower_slot = "wiring_tower";
  message.valid = true;
  message.confidence = 0.9F;
  message.edge_alignment_valid = true;
  message.center_uncertainty_m = 0.001;
  message.dx_m = 0.001;
  message.dy_m = 0.001;

  publisher->publish(message);

  EXPECT_TRUE(spin_until(executor, kWait,
                         [&] { return blackboard->alignment("wiring_tower") != nullptr; }))
    << "话题名 /nuwa/vision/layer_alignment 上没有收到消息";

  EXPECT_EQ(blackboard->alignment_truth("wiring_tower", node->get_clock()->now().seconds(), 0.010),
            nmr::Truth::TRUE);
}

// ---------------------------------------------------------------------------
// 反向：错误话题名不应该被收到
// ---------------------------------------------------------------------------
TEST(NodeWiringTest, WrongTopicIsNotReceived)
{
  auto blackboard = std::make_shared<nmr::Blackboard>();
  auto node = std::make_shared<nmr::MissionBlackboardNode>(rclcpp::NodeOptions{}, blackboard);
  auto publisher_node = std::make_shared<rclcpp::Node>("wiring_wrong_topic_pub");

  // 故意拼错（少了 vision 段）。
  auto publisher = publisher_node->create_publisher<nvwa_interfaces::msg::SlotRecordArray>(
    "/nuwa/world_state", 10);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(publisher_node);

  nvwa_interfaces::msg::SlotRecordArray message;
  message.header.stamp = node->get_clock()->now();
  nvwa_interfaces::msg::SlotRecord record;
  record.header = message.header;
  record.slot_id = "wrong_topic_slot";
  record.state = "EMPTY";
  record.confidence = 0.9F;
  record.source_level = 0;
  message.items.push_back(record);

  publisher->publish(message);

  // 这条断言是这个测试对"话题名对不对"的**唯一**约束力来源。
  // 没有它，正向测试在订阅名写错时也会因为别的原因（比如恰好同名）通过。
  EXPECT_FALSE(spin_until(executor, std::chrono::milliseconds(600),
                          [&] { return blackboard->slot("wrong_topic_slot") != nullptr; }))
    << "发到 /nuwa/world_state 的消息不该被 /nuwa/vision/world_state 的订阅收到";

  // 黑板也不该因为"发过消息"就看起来健康。
  EXPECT_FALSE(blackboard->world_state_stream().seen);
}

// ---------------------------------------------------------------------------
// 节点自身
// ---------------------------------------------------------------------------
TEST(NodeWiringTest, NodeHasNoForeignSubscriptions)
{
  auto node = std::make_shared<nmr::MissionBlackboardNode>();
  // 任务层在 P2 阶段只读视觉事实。**不订阅速度话题、不订阅自己的输出**：
  // 一条"任务层也在听 cmd_vel"的接线会让它在 P7 之后有自环风险。
  const auto topics = node->get_topic_names_and_types();
  EXPECT_EQ(topics.count("/nuwa/br/cmd_vel_servo"), 0u);
  EXPECT_EQ(topics.count("/nuwa/br/cmd_vel_logo"), 0u);
  // 也不发布任何东西。
  EXPECT_TRUE(node->get_publishers_info_by_topic("/nuwa/vision/world_state").empty());
}

TEST(NodeWiringTest, ClockSourceUsesNodeClock)
{
  auto node = std::make_shared<nmr::MissionBlackboardNode>();
  const auto clock = node->clock_source();
  ASSERT_NE(clock, nullptr);
  // 与节点时钟同基准（仿真 use_sim_time 时才会走 /clock）。
  EXPECT_NEAR(clock->now_s(), node->get_clock()->now().seconds(), 1.0);
  EXPECT_TRUE(clock->is_jumpable());
}

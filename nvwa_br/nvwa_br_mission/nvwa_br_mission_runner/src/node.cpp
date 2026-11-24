#include "nvwa_br_mission_runner/node.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <utility>

#include "nvwa_br_mission_runner/convert.hpp"

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// RosClockSource
// ---------------------------------------------------------------------------
double RosClockSource::now_s() const
{
  if (!clock_) {
    // 没有时钟就没有"当前时刻"。返回 0 会让所有龄期为负、所有超时永不触发。
    return 0.0;
  }
  return clock_->now().seconds();
}

// ---------------------------------------------------------------------------
// MissionBlackboardNode
// ---------------------------------------------------------------------------
MissionBlackboardNode::MissionBlackboardNode(const rclcpp::NodeOptions & options,
                                             BlackboardPtr blackboard)
: rclcpp::Node("nuwa_mission_blackboard", options),
  blackboard_(blackboard ? std::move(blackboard) : std::make_shared<Blackboard>())
{
  // 时钟源与节点共用同一个时钟：任务层的"超时"和视觉事实的时间戳必须同基准。
  clock_source_ = std::make_shared<RosClockSource>(get_clock());

  // 参数：话题名允许覆盖（现场换名很常见），默认与 M1–M7 的实际话题一致。
  // 这里**写死成视觉侧的既有名字**而不是自己发明一套：任务层是纯消费者。
  const std::string world_state_topic =
    declare_parameter<std::string>("world_state_topic", "/nuwa/vision/world_state");
  const std::string tower_topic =
    declare_parameter<std::string>("tower_topic", "/nuwa/vision/towers");
  const std::string alignment_topic =
    declare_parameter<std::string>("alignment_topic", "/nuwa/vision/layer_alignment");

  // 事实门控阈值走参数，默认值来自 FactPolicy（全部是待实测标定初值）。
  FactPolicy policy;
  policy.max_age_s = declare_parameter<double>("max_fact_age_s", policy.max_age_s);
  policy.min_confidence =
    declare_parameter<double>("min_confidence", static_cast<double>(policy.min_confidence));
  policy.max_stream_gap_s =
    declare_parameter<double>("max_stream_gap_s", policy.max_stream_gap_s);
  policy.expected_frame_id =
    declare_parameter<std::string>("expected_frame_id", policy.expected_frame_id);
  const int max_level = declare_parameter<int>("max_usable_source_level", 2);
  policy.max_usable_level = source_level_from_code(static_cast<std::uint8_t>(
    std::max(0, std::min(3, max_level))));

  Blackboard::Config config;
  config.fact = policy;
  blackboard_->mutable_config() = config;

  // 订阅。QoS 用默认（reliable, depth 10）。
  // **不用** transient_local：任务层要的是"现在怎么样"，
  // 拿到一个启动前的历史快照比没有更危险（它会看起来像新鲜事实）。
  world_state_sub_ = create_subscription<nvwa_interfaces::msg::SlotRecordArray>(
    world_state_topic, 10,
    [this](nvwa_interfaces::msg::SlotRecordArray::ConstSharedPtr message) {
      on_world_state(message);
    });

  tower_sub_ = create_subscription<nvwa_interfaces::msg::TowerArray>(
    tower_topic, 10,
    [this](nvwa_interfaces::msg::TowerArray::ConstSharedPtr message) { on_towers(message); });

  alignment_sub_ = create_subscription<nvwa_interfaces::msg::LayerAlignment>(
    alignment_topic, 10,
    [this](nvwa_interfaces::msg::LayerAlignment::ConstSharedPtr message) {
      on_alignment(message);
    });

  // 低频摘要：让节点在运行时自证"收到了什么、判成什么"。
  const double report_period_s = declare_parameter<double>("report_period_s", 5.0);
  if (report_period_s > 0.0) {
    const auto period = std::chrono::duration<double>(report_period_s);
    report_timer_ = create_wall_timer(period, [this]() { log_summary(); });
  }

  RCLCPP_INFO(get_logger(),
              "任务层黑板已启动：world_state=%s towers=%s alignment=%s "
              "(max_age=%.3fs min_conf=%.2f frame=%s)",
              world_state_topic.c_str(), tower_topic.c_str(), alignment_topic.c_str(),
              policy.max_age_s, static_cast<double>(policy.min_confidence),
              policy.expected_frame_id.c_str());
}

void MissionBlackboardNode::on_world_state(
  const nvwa_interfaces::msg::SlotRecordArray::ConstSharedPtr & message)
{
  const double received_s = clock_source_->now_s();

  // 批次 stamp：消息头的时间。所有 item 共用。
  FactStamp batch = stamp_from_header(message->header.stamp.sec, message->header.stamp.nanosec,
                                      received_s);

  const auto items = to_slot_facts(*message, received_s);
  const auto results = blackboard_->ingest_world_state(items, batch, received_s);

  // 只对"被拒"和"不可用"记日志，不对每条正常事实刷日志：
  // 10 Hz × 十几个槽位会把日志冲掉，而真正要看的恰恰是异常那几条。
  for (std::size_t i = 0; i < results.size() && i < items.size(); ++i) {
    if (results[i] == Ingest::REJECTED_OLDER || results[i] == Ingest::REJECTED_DUPLICATE) {
      RCLCPP_DEBUG(get_logger(), "world_state 丢弃 %s（%s）", items[i].slot_id.c_str(),
                   to_string(results[i]));
    }
  }

  // 永久性配置问题要在现场"看得见"而不是埋在 DEBUG 里：
  // 整批 frame_id 都不是期望坐标系，说明 topic 接错了或视觉配置错了。
  if (!items.empty() && !items.front().frame_id.empty() &&
      !blackboard_->config().fact.expected_frame_id.empty() &&
      items.front().frame_id != blackboard_->config().fact.expected_frame_id) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "world_state 的 frame_id=%s 与期望 %s 不符，事实将一律按 UNKNOWN 处理",
                         items.front().frame_id.c_str(),
                         blackboard_->config().fact.expected_frame_id.c_str());
  }
}

void MissionBlackboardNode::on_towers(
  const nvwa_interfaces::msg::TowerArray::ConstSharedPtr & message)
{
  const double received_s = clock_source_->now_s();
  FactStamp batch = stamp_from_header(message->header.stamp.sec, message->header.stamp.nanosec,
                                      received_s);

  const auto items = to_tower_facts(*message, received_s);
  (void)blackboard_->ingest_towers(items, batch, received_s);

  if (!items.empty() && !items.front().frame_id.empty() &&
      !blackboard_->config().fact.expected_frame_id.empty() &&
      items.front().frame_id != blackboard_->config().fact.expected_frame_id) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "towers 的 frame_id=%s 与期望 %s 不符，塔事实将一律按 UNKNOWN 处理",
                         items.front().frame_id.c_str(),
                         blackboard_->config().fact.expected_frame_id.c_str());
  }
}

void MissionBlackboardNode::on_alignment(
  const nvwa_interfaces::msg::LayerAlignment::ConstSharedPtr & message)
{
  const double received_s = clock_source_->now_s();
  const auto fact = to_alignment_fact(*message, received_s);
  const auto result = blackboard_->ingest_alignment(fact, received_s);

  if (result == Ingest::REJECTED_OLDER || result == Ingest::REJECTED_DUPLICATE) {
    RCLCPP_DEBUG(get_logger(), "layer_alignment 丢弃 %s（%s）", fact.tower_slot.c_str(),
                 to_string(result));
  }
}

void MissionBlackboardNode::log_summary() const
{
  RCLCPP_INFO(get_logger(), "%s", blackboard_->summary(clock_source_->now_s()).c_str());
}
}  // namespace nvwa::mission

// 定位健康状态聚合节点：把两条健康通路合成**唯一权威出口**。
//
//   /br/localization/health_odom ─┐
//                                  ├─> 本节点 -> /br/localization/health（12 个消费者）
//   /br/localization/wd_health  ──┘
//
// 为什么不是"让每个消费者各订两个"：那只是把同一个判断复制 12 份，
// 迟早有两份不一致（B-09 的"有效位延迟"就是这种复制的结果）。
// 判断只做一次，放在这里。
#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include "nvwa_interfaces/msg/localization_health.hpp"
#include "nvwa_localization_health/health_fusion.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nvwa::localization
{
class LocalizationHealthAggregator : public rclcpp::Node
{
public:
  LocalizationHealthAggregator()
  : rclcpp::Node("localization_health_aggregator")
  {
    FusionParams params;
    params.source_timeout_s = declare_parameter<double>("source_timeout_s", 0.3);
    params.max_future_skew_s = declare_parameter<double>("max_future_skew_s", 0.05);
    // 是否要求全局定位参与判定。
    //   重定位模式（有先验图 + small_gicp）-> true：两条来源缺一不可
    //   纯里程计模式（没有先验图，没有 map->odom）-> false：
    //     Watchdog 缺位算预期，里程计独自决定状态，global_pose_valid 恒 false
    // 默认 true：不做任何配置时保持最严格的判定。
    params.require_global_localization = declare_parameter<bool>(
      "require_global_localization", true);
    const auto odom_topic = declare_parameter<std::string>(
      "odom_health_topic", "/br/localization/health_odom");
    const auto watchdog_topic = declare_parameter<std::string>(
      "watchdog_health_topic", "/br/localization/wd_health");
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/br/localization/health");
    const auto rate_hz = declare_parameter<double>("publish_rate_hz", 20.0);

    fusion_.reset(params);

    odom_sub_ = create_subscription<nvwa_interfaces::msg::LocalizationHealth>(
      odom_topic, rclcpp::QoS(10),
      [this](nvwa_interfaces::msg::LocalizationHealth::ConstSharedPtr msg) {
        fusion_.onOdomHealth(
          static_cast<int>(msg->state), stampOf(*msg), msg->position_std_m,
          msg->yaw_std_rad, msg->odom_valid, msg->global_pose_valid, msg->reason);
      });
    watchdog_sub_ = create_subscription<nvwa_interfaces::msg::LocalizationHealth>(
      watchdog_topic, rclcpp::QoS(10),
      [this](nvwa_interfaces::msg::LocalizationHealth::ConstSharedPtr msg) {
        fusion_.onWatchdogHealth(
          static_cast<int>(msg->state), stampOf(*msg), msg->position_std_m,
          msg->yaw_std_rad, msg->odom_valid, msg->global_pose_valid, msg->reason);
      });

    health_pub_ = create_publisher<nvwa_interfaces::msg::LocalizationHealth>(output_topic, 10);

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz));
    timer_ = create_wall_timer(period, [this]() {publish();});
  }

private:
  static double stampOf(const nvwa_interfaces::msg::LocalizationHealth & msg)
  {
    // 用采集时间戳而不是 now()：now() 会让"发布者还在发但内容不更新"永远检测不出来。
    return static_cast<double>(msg.header.stamp.sec) +
           static_cast<double>(msg.header.stamp.nanosec) * 1e-9;
  }

  double now_s()
  {
    return static_cast<double>(get_clock()->now().nanoseconds()) * 1e-9;
  }

  void publish()
  {
    const auto now = get_clock()->now();
    const FusedHealth fused = fusion_.fuse(static_cast<double>(now.nanoseconds()) * 1e-9);

    nvwa_interfaces::msg::LocalizationHealth health;
    health.header.stamp = now;
    health.header.frame_id = "map";
    health.state = fused.state;
    health.position_std_m = fused.position_std_m;
    health.yaw_std_rad = fused.yaw_std_rad;
    // 分解量一并发布：下游能看出"配准已经测出来多少、缺的是哪一半"，
    // 而不是只看到一个没有出处的 NaN。
    health.registration_position_std_m = fused.registration_position_std_m;
    health.registration_yaw_std_rad = fused.registration_yaw_std_rad;
    health.odom_position_std_m = fused.odom_position_std_m;
    health.odom_yaw_std_rad = fused.odom_yaw_std_rad;
    health.uncertainty_complete = fused.uncertainty_complete;
    health.odom_valid = fused.odom_valid;
    health.global_pose_valid = fused.global_pose_valid;
    health.reason = fused.reason;
    health_pub_->publish(health);

    if (fused.reason != last_reason_) {
      last_reason_ = fused.reason;
      RCLCPP_INFO(
        get_logger(), "定位健康：state=%d(%s) reason=%s",
        static_cast<int>(fused.state), healthStateName(fused.state), fused.reason.c_str());
    }
  }

  HealthFusion fusion_;
  std::string last_reason_;
  rclcpp::Subscription<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr odom_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr watchdog_sub_;
  rclcpp::Publisher<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace nvwa::localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nvwa::localization::LocalizationHealthAggregator>());
  rclcpp::shutdown();
  return 0;
}

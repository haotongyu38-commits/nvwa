// 底盘速度安全闸门的 ROS 2 外壳。
//
// 话题拓扑（闸门只在中间加一层，不改变上下游的帧约定）：
//
//   /cmd_vel_nav2_result ──┬──> fake_vel_transform ──> /cmd_vel ──┐
//                          │                                     ├─> 闸门 ─> /br/controller/cmd_vel_requested
//                          └─────────────────────────────────────┘        （serial_node 消费）
//   /br/localization/health ─┐
//   /nvwa/br/estop ──────────┼─> 闸门（失效即零）
//   /br/navigation/canceled ─┘
//
// 为什么闸门同时订"导航命令"和"变换结果"：
//   放行权来自导航命令（唯一真值），数值来自变换结果（带帧修正）。
//   只订变换结果的话，上游重放历史速度时闸门无从分辨。
#include <algorithm>
#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nvwa_chassis_velocity_gate/chassis_velocity_gate.hpp"
#include "nvwa_interfaces/msg/localization_health.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace nvwa::navigation
{
class ChassisVelocityGateNode : public rclcpp::Node
{
public:
  ChassisVelocityGateNode()
  : rclcpp::Node("chassis_velocity_gate")
  {
    GateParams params;
    params.command_timeout_s = declare_parameter<double>("command_timeout_s", 0.3);
    params.transform_timeout_s = declare_parameter<double>("transform_timeout_s", 0.3);
    params.zero_eps = declare_parameter<double>("zero_eps", 1e-6);
    params.conservation_tol = declare_parameter<double>("conservation_tol", 1e-3);
    params.expected_spin_radps = declare_parameter<double>("expected_spin_radps", 0.0);
    params.allow_degraded = declare_parameter<bool>("allow_degraded", false);
    const auto nav_topic = declare_parameter<std::string>(
      "nav_command_topic", "/cmd_vel_nav2_result");
    const auto transformed_topic = declare_parameter<std::string>("transformed_topic", "/cmd_vel");
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/br/controller/cmd_vel_requested");
    const auto health_topic = declare_parameter<std::string>(
      "localization_health_topic", "/br/localization/health");
    const auto estop_topic = declare_parameter<std::string>("estop_topic", "/nvwa/br/estop");
    const auto canceled_topic = declare_parameter<std::string>(
      "nav_canceled_topic", "/br/navigation/canceled");
    const auto diagnostic_topic = declare_parameter<std::string>(
      "diagnostic_topic", "/br/navigation/velocity_gate");
    const auto rate_hz = declare_parameter<double>("publish_rate_hz", 20.0);

    gate_.reset(params);

    nav_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      nav_topic, rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        gate_.onNavCommand(msg->linear.x, msg->linear.y, msg->angular.z, now_s());
      });
    transformed_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      transformed_topic, rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        gate_.onTransformedCommand(msg->linear.x, msg->linear.y, msg->angular.z, now_s());
      });
    health_sub_ = create_subscription<nvwa_interfaces::msg::LocalizationHealth>(
      health_topic, rclcpp::QoS(10),
      [this](nvwa_interfaces::msg::LocalizationHealth::ConstSharedPtr msg) {
        gate_.onLocalizationState(static_cast<int>(msg->state), now_s());
      });
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      estop_topic, rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        gate_.setEstop(msg->data);
        if (msg->data) {
          RCLCPP_WARN(get_logger(), "急停生效：底盘速度归零");
        }
      });
    canceled_sub_ = create_subscription<std_msgs::msg::Bool>(
      canceled_topic, rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        // 电平语义：true 闩锁、false 明确恢复。
        gate_.onNavCanceled(msg->data, now_s());
        if (msg->data) {
          RCLCPP_WARN(get_logger(), "导航取消已确认：底盘速度闩锁为零");
        } else {
          RCLCPP_INFO(get_logger(), "导航取消已恢复");
        }
      });

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_topic, 10);
    reason_pub_ = create_publisher<std_msgs::msg::String>(diagnostic_topic, 10);

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz));
    timer_ = create_wall_timer(period, [this]() {publishResolved();});
  }

  const GateParams & params() const { return gate_.params(); }

private:
  // 非 const：rclcpp::Node::get_clock() 不是 const 成员函数。
  double now_s()
  {
    return static_cast<double>(get_clock()->now().nanoseconds()) * 1e-9;
  }

  void publishResolved()
  {
    const GateOutput output = gate_.resolve(now_s());

    geometry_msgs::msg::Twist command;
    // 未放行时**发零**而不是不发：底盘侧靠持续心跳判活，
    // 停发会被当成链路断，而"发零"是明确的停车指令。
    command.linear.x = output.vx_mps;
    command.linear.y = output.vy_mps;
    command.angular.z = output.wz_radps;
    cmd_pub_->publish(command);

    if (output.reason != last_reason_) {
      last_reason_ = output.reason;
      std_msgs::msg::String message;
      message.data = output.reason + " | " + gate_.describe();
      reason_pub_->publish(message);
      if (output.reason == "PASS") {
        RCLCPP_INFO(get_logger(), "速度放行：%s", message.data.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "速度拦截：%s", message.data.c_str());
      }
    }
  }

  ChassisVelocityGate gate_;
  std::string last_reason_{"UNINITIALIZED"};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr transformed_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr health_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr canceled_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr reason_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace nvwa::navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nvwa::navigation::ChassisVelocityGateNode>());
  rclcpp::shutdown();
  return 0;
}

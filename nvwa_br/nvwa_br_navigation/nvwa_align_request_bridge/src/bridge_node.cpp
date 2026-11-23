// 视觉对齐请求 -> 唯一速度出口（见 align_command.hpp 的说明）。
#include "nvwa_align_request_bridge/align_command.hpp"

#include <algorithm>
#include <chrono>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "nvwa_interfaces/msg/servo_velocity.hpp"
#include "nvwa_velocity_arbiter/velocity_arbiter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace nvwa::navigation
{
class AlignRequestBridge : public rclcpp::Node
{
public:
  AlignRequestBridge()
  : rclcpp::Node("nvwa_align_request_bridge")
  {
    request_timeout_s_ = declare_parameter<double>("request_timeout_s", 0.5);
    const auto command_topic =
      declare_parameter<std::string>("servo_velocity_topic", "/nvwa/tr/servo/velocity");
    const auto estop_topic = declare_parameter<std::string>("estop_topic", "/nvwa/br/estop");
    const auto cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/nvwa/br/cmd_vel");
    const auto rate_hz = declare_parameter<double>("publish_rate_hz", 20.0);

    arbiter_.request_timeout_s = request_timeout_s_;

    command_sub_ = create_subscription<nvwa_interfaces::msg::ServoVelocity>(
      command_topic, rclcpp::QoS(10),
      [this](const nvwa_interfaces::msg::ServoVelocity::ConstSharedPtr message) {
        on_command(*message);
      });
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      estop_topic, rclcpp::QoS(10),
      [this](const std_msgs::msg::Bool::ConstSharedPtr message) {
        arbiter_.set_estop(message->data);
        if (message->data) {
          RCLCPP_WARN(get_logger(), "急停生效：速度输出归零");
        }
      });
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz));
    timer_ = create_wall_timer(period, [this]() {publish_resolved();});
  }

private:
  void on_command(const nvwa_interfaces::msg::ServoVelocity & message)
  {
    // 回调里只做"翻译 + 入队"，绝不等任何动作结束：这是工作书对中断式事件系统的硬要求。
    const double now_s = now_s_();
    const AlignCommand command = to_align_command(message, now_s);
    arbiter_.request(make_align_request(command), now_s);
  }

  void publish_resolved()
  {
    const double now_s = now_s_();
    const VelocityOutput output = arbiter_.resolve(now_s);
    geometry_msgs::msg::Twist twist;
    if (output.engaged) {
      twist.linear.x = output.vx_mps;
      twist.linear.y = output.vy_mps;
      twist.angular.z = output.wz_radps;
    }
    cmd_vel_pub_->publish(twist);

    if (output.active_source != last_source_) {
      RCLCPP_INFO(get_logger(), "速度控制权：%s", output.active_source.c_str());
      last_source_ = output.active_source;
    }
  }

  double now_s_()
  {
    return static_cast<double>(get_clock()->now().nanoseconds()) * 1e-9;
  }

  double request_timeout_s_ = 0.5;
  VelocityArbiter arbiter_;
  std::string last_source_{"NONE"};
  rclcpp::Subscription<nvwa_interfaces::msg::ServoVelocity>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace nvwa::navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nvwa::navigation::AlignRequestBridge>());
  rclcpp::shutdown();
  return 0;
}

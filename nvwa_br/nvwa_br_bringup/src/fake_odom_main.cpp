#include "nvwa_br_bringup/fake_odom.hpp"

#include <cmath>
#include <iostream>
#include <memory>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "nvwa_br_bringup/args.hpp"
#include "nvwa_br_bringup/script_util.hpp"

namespace nvwa::bringup
{
namespace
{
class FakeOdomNode : public rclcpp::Node
{
public:
  explicit FakeOdomNode(const FakeOdomOptions & options)
  : rclcpp::Node("meic_fake_odom"), options_(options), started_(monotonic_seconds())
  {
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    publisher_ = create_publisher<nav_msgs::msg::Odometry>(options_.topic, qos);
    // 频率下限 1 Hz：再低就等于"没在发"，而 I1 的时间窗是 300 ms 量级。
    const double rate = std::max(options_.rate, 1.0);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() { tick(); });
    const std::string mode = options_.drift
      ? "正弦移动（I1 应一直判 NOT_STATIC）"
      : "静止（300 ms 后 I1 满足）";
    RCLCPP_INFO(
      get_logger(), "假里程计 -> %s，%.0f Hz，模式：%s", options_.topic.c_str(), rate,
      mode.c_str());
  }

private:
  void tick()
  {
    const OdomSample sample = fake_odom_sample(options_, monotonic_seconds() - started_);
    nav_msgs::msg::Odometry message;
    message.header.stamp = now();
    message.header.frame_id = options_.frame_id;
    message.child_frame_id = options_.child_frame_id;
    message.pose.pose.position.x = sample.x;
    message.pose.pose.position.y = sample.y;
    // 只有绕 z 的偏航：台架不需要滚转/俯仰，而四元数仍然要按单位四元数写全，
    // 否则下游用 (0,0,0,0) 做归一化会得到 NaN。
    message.pose.pose.orientation.x = 0.0;
    message.pose.pose.orientation.y = 0.0;
    message.pose.pose.orientation.z = std::sin(sample.yaw / 2.0);
    message.pose.pose.orientation.w = std::cos(sample.yaw / 2.0);
    publisher_->publish(message);
  }

  FakeOdomOptions options_;
  double started_ = 0.0;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int run_fake_odom(const FakeOdomOptions & options)
{
  auto node = std::make_shared<FakeOdomNode>(options);
  NodeSpinner spinner(node);
  // 空转直到上下文关闭：Ctrl-C 由 rclcpp 的信号处理置 shutdown，
  // spin_once 返回 false 后干净退出（不打印异常栈）。
  while (spinner.spin_once(std::chrono::milliseconds(100))) {
  }
  return 0;
}
}  // namespace nvwa::bringup

// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  using namespace nvwa::bringup;

  ArgParser parser(
    "ros2 run nvwa_br_bringup fake_odom",
    "台架假里程计（让 I1 静止判定可成立）。默认静止；--drift 用于自测 I1 会拦住运动。");
  parser.add_option("topic", "发布话题", "/nuwa/br/odometry");
  parser.add_option("frame-id", "header.frame_id", "odom");
  parser.add_option("child-frame-id", "child_frame_id", "base_link");
  parser.add_option("rate", "发布频率（Hz）", "20.0");
  parser.add_option("x", "初始 x（米）", "0.0");
  parser.add_option("y", "初始 y（米）", "0.0");
  parser.add_option("yaw", "初始偏航（弧度）", "0.0");
  parser.add_flag("drift", "正弦移动 0.1 m（用来验证 I1 真的会拦住运动中的观测）");

  std::string error;
  const ArgParser::Result parsed = parser.parse(argc, argv, error);
  if (parsed == ArgParser::Result::HELP) {
    std::cout << parser.help_text();
    return 0;
  }
  if (parsed == ArgParser::Result::ERROR) {
    std::cerr << "[FAIL] " << error << "\n";
    return 2;
  }

  FakeOdomOptions options;
  options.topic = parser.get("topic");
  options.frame_id = parser.get("frame-id");
  options.child_frame_id = parser.get("child-frame-id");
  options.drift = parser.flag("drift");
  if (!to_double(parser.get("rate"), options.rate) || options.rate <= 0.0) {
    std::cerr << "[FAIL] --rate 需要正数（Hz）\n";
    return 2;
  }
  if (!to_double(parser.get("x"), options.x) || !to_double(parser.get("y"), options.y) ||
    !to_double(parser.get("yaw"), options.yaw))
  {
    std::cerr << "[FAIL] --x / --y / --yaw 需要数字\n";
    return 2;
  }

  return run_with_lifecycle(argc, argv, [&options]() { return run_fake_odom(options); });
}

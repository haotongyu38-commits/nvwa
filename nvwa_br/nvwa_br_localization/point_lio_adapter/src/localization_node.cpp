// 定位输出节点（A02/A03 的 ROS 接线）。
//
// 三件事，全部围绕"不骗下游"：
//   1. /br/localization/odometry      原始 Point-LIO 里程计（odom 系，不改动）
//   2. /br/localization/odometry_zero 开机归零后的位姿（zero 系；未冻结时不发布）
//   3. /br/localization/health        健康状态，usart_bridge 用它决定
//                                     LOCALIZATION 位是否有效
//
// 速度指令单独一条：/br/localization/velocity_cmd（TwistStamped）。
// 只有 velocity_cmd_valid 为 true 时才带非零值；**失效时发 0**，
// 绝不"保持上一帧"——遗留速度是车突然冲出去的经典原因。
#include <limits>
#include <algorithm>
#include <chrono>
#include <memory>
#include <string>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <nvwa_interfaces/msg/localization_health.hpp>

#include "point_lio_adapter/localization_health.hpp"
#include "point_lio_adapter/localization_mode.hpp"
#include "point_lio_adapter/odometry_zero.hpp"

namespace nvwa
{
namespace localization
{

namespace
{
// LocalizationHealth.state 的语义（与 usart_bridge 的 telemetry 约定一致）
constexpr std::uint8_t kStateUninitialized = 0;
constexpr std::uint8_t kStateOdomOnly = 1;
constexpr std::uint8_t kStateGlobalTracking = 2;
constexpr std::uint8_t kStateDegraded = 3;
constexpr std::uint8_t kStateLost = 4;
}  // namespace

class LocalizationNode : public rclcpp::Node
{
public:
  LocalizationNode()
  : rclcpp::Node("point_lio_localization")
  {
    const std::string mode_str = declare_parameter<std::string>("mode", "odom_only");
    if (mode_str == "odom_only") {
      mode_ = LocalizationMode::ODOM_ONLY;
    } else if (mode_str == "prior_gicp") {
      mode_ = LocalizationMode::GLOBAL_RELOCALIZATION;
    } else {
      RCLCPP_FATAL(get_logger(), "未知 mode=%s（只支持 odom_only / prior_gicp）", mode_str.c_str());
      throw std::runtime_error("invalid mode");
    }

    const std::string odom_topic = declare_parameter<std::string>("odom_topic", "/Odometry");
    const std::string global_topic =
      declare_parameter<std::string>("global_pose_topic", "/br/localization/global_pose");
    const std::string cmd_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel_nav");

    zero_options_.min_static_samples =
      static_cast<std::size_t>(declare_parameter<int>("min_static_samples", 20));
    zero_options_.static_linear_eps = declare_parameter<double>("static_linear_eps", 0.01);
    zero_options_.static_angular_eps = declare_parameter<double>("static_angular_eps", 0.02);
    zero_options_.max_sample_gap_s = declare_parameter<double>("max_sample_gap_s", 0.5);
    zero_options_.max_pose_age_s = declare_parameter<double>("max_pose_age_s", 0.5);
    zero_.reset(zero_options_);

    health_.max_global_pose_age_s = declare_parameter<double>("max_global_pose_age_s", 0.5);

    HealthPolicy health_policy;
    health_policy.max_position_jump_m = declare_parameter<double>("max_position_jump_m", 0.6);
    health_policy.max_yaw_jump_deg = declare_parameter<double>("max_yaw_jump_deg", 30.0);
    health_policy.good_frames_to_track =
      static_cast<int>(declare_parameter<int>("good_frames_to_track", 3));
    health_policy.bad_frames_to_degrade =
      static_cast<int>(declare_parameter<int>("bad_frames_to_degrade", 2));
    health_policy.bad_frames_to_lost =
      static_cast<int>(declare_parameter<int>("bad_frames_to_lost", 10));
    health_monitor_.reset(health_policy);
    cmd_fresh_timeout_s_ = declare_parameter<double>("cmd_fresh_timeout_s", 0.2);

    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>(
      "/br/localization/odometry", rclcpp::SensorDataQoS());
    pub_zero_ = create_publisher<nav_msgs::msg::Odometry>(
      "/br/localization/odometry_zero", rclcpp::SensorDataQoS());
    // 本节点只发**里程计侧**的健康（A-03）：它自己看不到全局漂移。
    // 权威出口 `/br/localization/health` 由 nvwa_localization_health 聚合器独占发布，
    // 它把这里的结论和 Watchdog 的全局漂移判定融合后再给 12 个消费者。
    pub_health_ = create_publisher<nvwa_interfaces::msg::LocalizationHealth>(
      declare_parameter<std::string>("health_topic", "/br/localization/health_odom"), 10);
    pub_cmd_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/br/localization/velocity_cmd", 10);

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {onOdometry(*msg);});

    // 全局位姿只在重定位模式下载入；纯里程计模式不订阅，避免"看着像有全局定位"
    if (mode_ == LocalizationMode::GLOBAL_RELOCALIZATION) {
      sub_global_ = create_subscription<nav_msgs::msg::Odometry>(
        global_topic, 10,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {onGlobalPose(*msg);});
    }

    // Nav2 速度：只用来判断"导航是否在主动输出"，不直接转发
    sub_cmd_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      cmd_topic, 10,
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {onVelocityCommand(*msg);});

    health_timer_ = create_wall_timer(
      std::chrono::milliseconds(100), [this]() {publishHealth();});

    RCLCPP_INFO(
      get_logger(), "定位节点启动：mode=%s odom=%s global=%s cmd=%s（静止样本阈值 %zu）",
      toString(mode_), odom_topic.c_str(), global_topic.c_str(), cmd_topic.c_str(),
      zero_options_.min_static_samples);
  }

private:
  static Eigen::Isometry3d toIso(const geometry_msgs::msg::Pose & p)
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
    Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    if (q.squaredNorm() > 1e-12) {
      T.linear() = q.normalized().toRotationMatrix();
    }
    return T;
  }

  static geometry_msgs::msg::Pose toPoseMsg(const Eigen::Isometry3d & T)
  {
    geometry_msgs::msg::Pose p;
    p.position.x = T.translation().x();
    p.position.y = T.translation().y();
    p.position.z = T.translation().z();
    const Eigen::Quaterniond q(T.linear());
    p.orientation.w = q.w();
    p.orientation.x = q.x();
    p.orientation.y = q.y();
    p.orientation.z = q.z();
    return p;
  }

  void onOdometry(const nav_msgs::msg::Odometry & msg)
  {
    const Eigen::Isometry3d T_odom_base = toIso(msg.pose.pose);

    Eigen::Matrix<double, 6, 1> twist;
    twist << msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z,
      msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z;

    const double stamp_s = static_cast<double>(msg.header.stamp.sec) +
      static_cast<double>(msg.header.stamp.nanosec) * 1e-9;

    const bool just_frozen = zero_.observe(T_odom_base, twist, stamp_s);
    if (just_frozen && !announced_freeze_) {
      announced_freeze_ = true;
      RCLCPP_INFO(
        get_logger(), "开机归零完成：t0 位姿 = [%.3f, %.3f, %.3f]（连续静止 %zu 帧）",
        zero_.status().freeze_pose.translation().x(),
        zero_.status().freeze_pose.translation().y(),
        zero_.status().freeze_pose.translation().z(),
        zero_.status().static_samples);
    }

    last_odom_stamp_s_ = stamp_s;
    health_.odom_valid = T_odom_base.matrix().allFinite();
    health_monitor_.observeOdom(health_.odom_valid, stamp_s);
    ++sequence_;

    // 1) 原始里程计（原样转发，不改动上游语义）
    pub_odom_->publish(msg);

    // 2) 归零位姿：未冻结就**不发布**（不是发单位矩阵）
    Eigen::Isometry3d T_zero_base;
    if (zero_.apply(T_odom_base, stamp_s, &T_zero_base)) {
      nav_msgs::msg::Odometry out = msg;
      out.header.frame_id = "zero";
      out.child_frame_id = msg.child_frame_id;
      out.pose.pose = toPoseMsg(T_zero_base);
      pub_zero_->publish(out);
    }

    publishOutput(msg.header.stamp, T_odom_base);
  }

  void onGlobalPose(const nav_msgs::msg::Odometry & msg)
  {
    const double stamp_s = static_cast<double>(msg.header.stamp.sec) +
      static_cast<double>(msg.header.stamp.nanosec) * 1e-9;

    // GICP 给出的"收敛"只是收敛，不代表对。跳变帧在这里被拦下，
    // **不进入** global_pose_，也不会污染下一次比较的基准。
    if (!health_monitor_.observeGlobalPose(toIso(msg.pose.pose), true, stamp_s)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "全局位姿被拒（%s，跳变 %.2f m / %.1f°），保留上一次可信位姿",
        health_monitor_.diagnostic().reason,
        health_monitor_.diagnostic().last_jump_m,
        health_monitor_.diagnostic().last_yaw_jump_deg);
      return;
    }
    global_pose_ = msg;
    health_.global_pose_valid = true;
    last_global_stamp_s_ = stamp_s;
  }

  void onVelocityCommand(const geometry_msgs::msg::TwistStamped & msg)
  {
    cmd_ = msg;
    last_cmd_stamp_s_ = static_cast<double>(msg.header.stamp.sec) +
      static_cast<double>(msg.header.stamp.nanosec) * 1e-9;
  }

  void publishOutput(const builtin_interfaces::msg::Time & stamp, const Eigen::Isometry3d & T_odom)
  {
    const double now_s = this->now().seconds();
    health_.global_pose_age_s = health_.global_pose_valid ?
      std::max(0.0, now_s - last_global_stamp_s_) : 1e9;
    health_.navigation_active = (now_s - last_cmd_stamp_s_) <= cmd_fresh_timeout_s_;
    health_.velocity_cmd_fresh = health_.navigation_active;

    VelocityCommand cmd;
    cmd.vx = cmd_.twist.linear.x;
    cmd.vy = cmd_.twist.linear.y;
    cmd.wz = cmd_.twist.angular.z;
    cmd.fresh = health_.velocity_cmd_fresh;

    // 纯里程计模式下用 zero 位姿，重定位模式下用全局位姿
    Eigen::Isometry3d pose = T_odom;
    if (mode_ == LocalizationMode::GLOBAL_RELOCALIZATION && health_.global_pose_valid) {
      pose = toIso(global_pose_.pose.pose);
    }

    const auto out = makeLocalizationOutput(mode_, pose, health_, cmd, sequence_);

    geometry_msgs::msg::TwistStamped cmd_msg;
    cmd_msg.header.stamp = stamp;
    cmd_msg.header.frame_id = "base_link";
    if (out.velocity_cmd_valid) {
      cmd_msg.twist.linear.x = out.vx;
      cmd_msg.twist.linear.y = out.vy;
      cmd_msg.twist.angular.z = out.wz;
    } else {
      // 失效时发 0，绝不保留上一帧
      cmd_msg.twist.linear.x = 0.0;
      cmd_msg.twist.linear.y = 0.0;
      cmd_msg.twist.angular.z = 0.0;
    }
    pub_cmd_->publish(cmd_msg);

    // 只有"速度有效"或"位姿有效"才需要在这里告警；UNINITIALIZED 由 publishHealth 报
    if (!out.pose_valid && health_.odom_valid && !warned_pose_invalid_) {
      warned_pose_invalid_ = true;
      RCLCPP_WARN(get_logger(), "定位位姿无效（%s），下游必须按 UNKNOWN 处理", out.reason);
    }
    if (out.pose_valid) {
      warned_pose_invalid_ = false;
    }
  }

  void publishHealth()
  {
    nvwa_interfaces::msg::LocalizationHealth msg;
    msg.header.stamp = now();
    msg.header.frame_id = (mode_ == LocalizationMode::ODOM_ONLY) ? "zero" : "map";

    // 状态与原因全部来自状态机（有 13 个用例守着），节点不再自己判
    const auto & diag = health_monitor_.diagnostic();
    msg.odom_valid = diag.odom_valid;
    msg.global_pose_valid = (diag.state == HealthState::GLOBAL_TRACKING);
    msg.state = static_cast<std::uint8_t>(diag.state);
    msg.reason = diag.reason != nullptr ? diag.reason : "UNKNOWN";

    // 没有可信协方差就填 **NaN**（= UNKNOWN），不能填 0。
    //
    // 填 0 的语义是"定位误差为零"，而下游（mission_generator / tower_clearance）
    // 只把 `0 <= std <= 0.05` 当作可信——于是"未测量"会被当成"完美精度"放行，
    // 直接污染五色石放置与塔体认证的判定。
    // AGENTS.md：不可观测 -> UNKNOWN。未知误差必须表达成未知。
    msg.position_std_m = std::numeric_limits<float>::quiet_NaN();
    msg.yaw_std_rad = std::numeric_limits<float>::quiet_NaN();

    pub_health_->publish(msg);
  }

  LocalizationMode mode_ = LocalizationMode::ODOM_ONLY;
  OdometryZero::Options zero_options_{};
  OdometryZero zero_{};
  HealthInput health_{};
  LocalizationHealthMonitor health_monitor_{};

  double last_odom_stamp_s_ = 0.0;
  double last_global_stamp_s_ = 0.0;
  double last_cmd_stamp_s_ = -1e9;
  double cmd_fresh_timeout_s_ = 0.2;
  std::uint32_t sequence_ = 0;

  bool announced_freeze_ = false;
  bool warned_pose_invalid_ = false;

  nav_msgs::msg::Odometry global_pose_{};
  geometry_msgs::msg::TwistStamped cmd_{};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_, pub_zero_;
  rclcpp::Publisher<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr pub_health_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_cmd_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_, sub_global_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_cmd_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};

}  // namespace localization
}  // namespace nvwa

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<nvwa::localization::LocalizationNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("point_lio_localization"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

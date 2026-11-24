// 定位链路监视器节点（外围，不动上游）。
//
// 直接从 TF 读 map->odom，从 /Odometry 读速度；发布 LocalizationHealth 与诊断。
#include <chrono>
#include <limits>
#include <memory>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "nvwa_localization_watchdog/watchdog_core.hpp"

namespace nvwa
{
namespace watchdog
{

class WatchdogNode : public rclcpp::Node
{
public:
  WatchdogNode()
  : rclcpp::Node("nvwa_localization_watchdog")
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/Odometry");

    WatchdogParams params;
    params.tf_timeout_s = declare_parameter<double>("tf_timeout_s", 1.0);
    params.max_correction_m = declare_parameter<double>("max_correction_m", 0.5);
    params.max_correction_yaw_deg = declare_parameter<double>("max_correction_yaw_deg", 20.0);
    params.static_linear_eps = declare_parameter<double>("static_linear_eps", 0.02);
    params.static_frames = static_cast<int>(declare_parameter<int>("static_frames", 10));
    params.static_drift_limit_m = declare_parameter<double>("static_drift_limit_m", 0.15);
    // 没有先验点云时 small_gicp 只发初始 map->odom，那不是重定位成功。
    // 由启动层按"先验 PCD 是否存在"设置；为 false 时监视器永不放行 TRACKING。
    params.prior_map_available = declare_parameter<bool>("prior_map_available", true);
    params.identity_correction_frames = static_cast<int>(
      declare_parameter<int>("identity_correction_frames", 40));
    params.max_consecutive_bad_corrections = static_cast<int>(
      declare_parameter<int>("max_consecutive_bad_corrections", 3));
    params.registration_period_degraded_s = declare_parameter<double>(
      "registration_period_degraded_s", 0.5);
    params.min_period_samples = static_cast<int>(
      declare_parameter<int>("min_period_samples", 10));
    params.period_window = static_cast<int>(declare_parameter<int>("period_window", 30));
    // 配准证据（inlier / 协方差 / 退化程度）只在配准器内部。
    // 没有它就不许声明 GLOBAL_TRACKING 代表定位可信——天花板是 DEGRADED。
    // 打开它的唯一途径是接入 RegistrationEvidence，见
    // docs/lidar/registration_evidence_contract.md。
    params.registration_evidence_available = declare_parameter<bool>(
      "registration_evidence_available", false);
    core_.reset(params);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    health_pub_ = create_publisher<nvwa_interfaces::msg::LocalizationHealth>(
      "/br/localization/wd_health", 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/br/localization/watchdog", 10);

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        core_.onVelocity(msg->twist.twist.linear.x, now().seconds());
      });

    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {poll();});

    RCLCPP_INFO(
      get_logger(), "定位链路监视器启动：%s -> %s（TF 超时 %.1f s）",
      map_frame_.c_str(), odom_frame_.c_str(), params.tf_timeout_s);
  }

private:
  static Eigen::Isometry3d toIso(const geometry_msgs::msg::Transform & t)
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(t.translation.x, t.translation.y, t.translation.z);
    const Eigen::Quaterniond q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
    if (q.squaredNorm() > 1e-12) {
      T.linear() = q.normalized().toRotationMatrix();
    }
    return T;
  }

  void poll()
  {
    const double t = now().seconds();
    try {
      const auto tf = tf_buffer_->lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
      // 关键：lookupTransform(TimePointZero) 取的是**缓存里最新的一帧**，
      // 上游停发之后它照样能返回同一个旧变换，不会自己过期。
      // 所以必须比较变换自带的时间戳：没有更新就只刷新陈旧计时。
      const double stamp_s = static_cast<double>(tf.header.stamp.sec) +
        static_cast<double>(tf.header.stamp.nanosec) * 1e-9;
      if (stamp_s > last_consumed_stamp_s_) {
        last_consumed_stamp_s_ = stamp_s;
        // 源时间戳（采集时刻）与接收时刻分开传：
        // 用接收时间当采集时间，一份挂了两分钟的旧 TF 只要刚被读到就是"新鲜"的。
        core_.onCorrection(toIso(tf.transform), stamp_s, t);
      } else {
        core_.tick(t);
      }
    } catch (const tf2::TransformException &) {
      // 查不到不代表出错：可能还没开始，交给 tf_age 判断陈旧
      core_.tick(t);
    }

    const auto & r = core_.report();

    nvwa_interfaces::msg::LocalizationHealth health;
    health.header.stamp = now();
    health.header.frame_id = map_frame_;
    health.state = r.state;
    health.odom_valid = r.has_tf;
    health.global_pose_valid = (r.state == 2);
    // 没有可信协方差就填 **NaN**（= UNKNOWN），绝不能填 0。
    //
    // 填 0 的语义是"定位误差为零"，而下游（mission_generator / tower_clearance）
    // 只把 `0 <= std <= 0.05` 当作可信——"未测量"会被当成"完美精度"放行，
    // 直接污染五色石放置与塔体认证的判定。
    // AGENTS.md：不可观测 -> UNKNOWN。未知误差必须表达成未知。
    health.position_std_m = std::numeric_limits<float>::quiet_NaN();
    health.yaw_std_rad = std::numeric_limits<float>::quiet_NaN();
    health.reason = r.reason;
    health_pub_->publish(health);

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = health.header.stamp;
    array.header.frame_id = map_frame_;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "nvwa_localization_watchdog/map_odom";
    status.hardware_id = odom_frame_;
    status.level = (r.state == 4) ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
      (r.state == 3) ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
      diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = r.reason;
    auto kv = [&status](const std::string & k, double v) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = k;
        item.value = std::to_string(v);
        status.values.push_back(item);
      };
    kv("state", r.state);
    kv("tf_age_s", r.tf_age_s);
    kv("last_correction_m", r.last_correction_m);
    kv("last_correction_yaw_deg", r.last_correction_yaw_deg);
    kv("static_drift_m", r.static_drift_m);
    kv("updates", static_cast<double>(r.updates));
    kv("jump_count", static_cast<double>(r.jump_count));
    kv("stationary", r.stationary ? 1.0 : 0.0);
    array.status.push_back(status);
    diag_pub_->publish(array);
  }

  std::string map_frame_, odom_frame_, odom_topic_;
  double last_consumed_stamp_s_ = -1.0;
  WatchdogCore core_{};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr health_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace watchdog
}  // namespace nvwa

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nvwa::watchdog::WatchdogNode>());
  rclcpp::shutdown();
  return 0;
}

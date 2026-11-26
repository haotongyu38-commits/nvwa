// 定位链路监视器节点（外围，不动上游）。
//
// 直接从 TF 读 map->odom，从 /Odometry 读速度；发布 LocalizationHealth 与诊断。
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <nvwa_interfaces/msg/registration_evidence.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "nvwa_localization_watchdog/watchdog_core.hpp"

namespace nvwa
{
namespace watchdog
{

namespace
{
double secondsOf(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}
}  // namespace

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
    core_.reset(params);

    // 期望的先验图身份。为空表示"未配置"——此时任何配准证据都判
    // PRIOR_MAP_MISMATCH，因为不知道用的是哪张图，就无法证明位姿对得上真实场地。
    core_.setPriorMapId(declare_parameter<std::string>("prior_map_id", ""));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    health_pub_ = create_publisher<nvwa_interfaces::msg::LocalizationHealth>(
      "/br/localization/wd_health", 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/br/localization/watchdog", 10);
    // A53-02：把三个**语义不同**的时间量分开，别混成一个"耗时"。
    //   tf_update_period  = 外部观测到的 map->odom 发布节奏
    //   tf_age            = 位姿本身有多旧（按源时间戳）
    //   registration_processing_time = GICP 内部计算耗时（外部**算不出来**）
    timing_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/br/localization/gicp_timing", 10);

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        // 四舵轮底盘需要用**完整**速度判静止：纯横移（vx=0, vy!=0）和
        // 原地旋转（v=0, wz!=0）都不是静止。只看 linear.x 会把两者都判成静止。
        //
        // nav_msgs/Odometry 的 twist.angular 本身就是旋转向量（Vector3），
        // 不是四元数，直接取模长即可，不需要再换算。
        const auto & tw = msg->twist.twist;
        const Eigen::Vector3d linear(tw.linear.x, tw.linear.y, tw.linear.z);
        const Eigen::Vector3d angular(tw.angular.x, tw.angular.y, tw.angular.z);
        core_.onVelocity(linear, angular, now().seconds());
      });

    // 配准证据：**唯一**能让健康状态达到 GLOBAL_TRACKING 的输入。
    // 没有任何人工开关可以替代——这一步不通，状态天花板就是 DEGRADED。
    const auto evidence_topic = declare_parameter<std::string>(
      "registration_evidence_topic", "/br/localization/registration_evidence");
    sub_evidence_ = create_subscription<nvwa_interfaces::msg::RegistrationEvidence>(
      evidence_topic, rclcpp::QoS(10),
      [this](nvwa_interfaces::msg::RegistrationEvidence::ConstSharedPtr msg) {
        EvidenceSample sample;
        sample.sequence = msg->registration_sequence;
        sample.epoch = msg->registration_epoch;
        sample.converged = msg->converged;
        sample.iterations = msg->iterations;
        sample.fitness_score = msg->fitness_score;
        sample.processing_time_ms = msg->processing_time_ms;
        sample.correspondences = msg->correspondences;
        sample.inliers = msg->inliers;
        sample.inlier_ratio = msg->inlier_ratio;
        sample.source_points = msg->source_points;
        sample.target_points = msg->target_points;
        sample.prior_map_id = msg->prior_map_id;
        // 原样搬运，**不做任何修补**：缺失/非法/退化的判定交给证据门
        // 和 nvwa_registration_health。这里若"顺手"填个默认值，
        // 就等于把 UNKNOWN 悄悄变成了一个看起来正常的精度。
        for (std::size_t i = 0; i < sample.pose_covariance.size(); ++i) {
          sample.pose_covariance[i] = msg->pose_covariance[i];
        }
        sample.source_stamp_s = secondsOf(msg->header.stamp);
        sample.tf_source_stamp_s = secondsOf(msg->tf_source_stamp);
        evidenceProcessingMs_ = std::isfinite(msg->processing_time_ms) ?
          static_cast<double>(msg->processing_time_ms) : std::numeric_limits<double>::quiet_NaN();
        core_.onRegistrationEvidence(sample, now().seconds());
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
    //
    // 但**有**可信协方差时必须把它传出去：过去这里无条件填 NaN，
    // 结果即使证据全部通过，下游仍然拿不到任何精度信息，精确任务永远做不了。
    // 现在的规则是：证据成立 -> 用已校验协方差折算出的真实不确定度；
    //               证据不成立 -> NaN（未知），且 state 也不会是 TRACKING。
    health.position_std_m = static_cast<float>(r.position_std_m);
    health.yaw_std_rad = static_cast<float>(r.yaw_std_rad);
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
    kv("consecutive_bad", static_cast<double>(r.consecutive_bad));
    kv("identity_frames", static_cast<double>(r.identity_frames));
    array.status.push_back(status);
    diag_pub_->publish(array);

    publishTiming(health.header.stamp, r);
  }

  // 计时诊断：**只报外部能观测到的量**。
  //
  // TF 更新周期不等于 GICP 计算耗时——中间还有线程调度、队列、发布抖动。
  // 把两者混成一个数会让人误以为"周期短 = 配准快"，进而把减少点数带来的
  // 耗时下降当成精度提高。计算耗时必须由配准器自己上报（RegistrationEvidence
  // 的 processing_time_ms），外部一律标 UNKNOWN。
  void publishTiming(const builtin_interfaces::msg::Time & stamp, const WatchdogReport & r)
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = stamp;
    array.header.frame_id = map_frame_;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "nvwa_localization_watchdog/gicp_timing";
    status.hardware_id = odom_frame_;
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = "TF_UPDATE_PERIOD observed; REGISTRATION_PROCESSING_TIME unavailable";

    auto kv_num = [&status](const std::string & key, double value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = std::to_string(value);
        status.values.push_back(item);
      };
    auto kv_text = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = value;
        status.values.push_back(item);
      };

    kv_num("tf_update_period_mean_s", r.mean_period_s);
    kv_num("tf_update_period_p95_s", r.p95_period_s);
    kv_num("tf_update_period_max_s", r.max_period_s);
    kv_num("tf_update_period_samples", static_cast<double>(r.period_samples));
    kv_num("tf_source_age_s", r.tf_age_s);
    kv_num("tf_receipt_age_s", r.tf_receipt_age_s);

    // 计算耗时：没有证据就是 UNKNOWN，不能拿 TF 周期冒充。
    if (core_.report().evidence_verified && std::isfinite(evidenceProcessingMs_)) {
      kv_num("registration_processing_time_ms", evidenceProcessingMs_);
    } else {
      kv_text("registration_processing_time_ms", "UNKNOWN");
    }
    kv_text("registration_processing_time_source", "upstream registration evidence only");
    kv_text("evidence_status", evidenceStatusName(core_.report().evidence_status));
    kv_num("evidence_verified", core_.report().evidence_verified ? 1.0 : 0.0);

    array.status.push_back(status);
    timing_pub_->publish(array);
  }

  std::string map_frame_, odom_frame_, odom_topic_;
  double last_consumed_stamp_s_ = -1.0;
  WatchdogCore core_{};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr health_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr timing_pub_;
  double evidenceProcessingMs_ = std::numeric_limits<double>::quiet_NaN();
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<nvwa_interfaces::msg::RegistrationEvidence>::SharedPtr sub_evidence_;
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

// 重定位点云过滤 ROS 2 节点（A05）。
//
// 数据链：Point-LIO 点云 -> TF 转到重力对齐坐标系 -> 过滤 -> small_gicp
//
// 三条不变量（与 cloud_filter.hpp 的用例一一对应）：
//   1. 高度过滤相对**当前平台**：platform_z 从 TF(gravity_frame -> base_frame) 的 z 取，
//      不是写死的绝对高度，否则站上平台就会把上层结构切掉。
//   2. platform_z 拿不到（TF 超时/过期/非有限）时**不发布点云**，并告警；
//      宁可不给 GICP 数据，也不能给它一份"被错误高度切过"的云。
//   3. 每帧都发布统计，且 input = output + Σremoved 必须成立。
//
// 本节点**不修改** Point-LIO 的原始点云，只消费它。
#include <array>
#include <chrono>
#include <memory>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "relocalization_cloud_filter/cloud_filter.hpp"
#include "relocalization_cloud_filter/timing_stats.hpp"

namespace nvwa
{
namespace relocalization
{

class RelocalizationFilterNode : public rclcpp::Node
{
public:
  RelocalizationFilterNode()
  : rclcpp::Node("relocalization_cloud_filter")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/cloud_registered");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/br/localization/cloud_filtered");
    gravity_frame_ = declare_parameter<std::string>("gravity_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 0.05);

    // 默认全部关闭：参数没有实测标定前不许悄悄删点。
    params_.ceiling_height_m = declare_parameter<double>("ceiling_height_m", 0.0);
    params_.floor_cut_m = declare_parameter<double>("floor_cut_m", 0.0);
    params_.self_radius_m = declare_parameter<double>("self_radius_m", 0.35);
    params_.voxel_size_m = declare_parameter<double>("voxel_size_m", 0.0);
    params_.max_range_m = declare_parameter<double>("max_range_m", 0.0);

    const std::string problem = validateParams(params_);
    if (!problem.empty()) {
      RCLCPP_FATAL(get_logger(), "过滤参数非法，拒绝启动：%s", problem.c_str());
      throw std::runtime_error(problem);
    }
    if (params_.ceiling_height_m <= 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "ceiling_height_m <= 0：天花板过滤**关闭**。这不是「没问题」，"
        "而是还没有场地实测高度。请先填 field/field_geometry.yaml。");
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    pub_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, rclcpp::SensorDataQoS());
    pub_diag_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/br/localization/filter_diagnostics", 10);

    sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onCloud(*msg);});

    RCLCPP_INFO(
      get_logger(), "重定位点云过滤已启动：%s -> %s（重力系 %s，基座 %s）",
      input_topic_.c_str(), output_topic_.c_str(),
      gravity_frame_.c_str(), base_frame_.c_str());
  }

private:
  void onCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    const auto t0 = std::chrono::steady_clock::now();

    // ---- 平台高度：TF(gravity -> base) 的 z ----
    double platform_z = 0.0;
    std::array<double, 3> self_center{{0.0, 0.0, 0.0}};
    bool platform_ok = false;
    try {
      const auto tf = tf_buffer_->lookupTransform(
        gravity_frame_, base_frame_, msg.header.stamp,
        rclcpp::Duration::from_seconds(tf_timeout_sec_));
      self_center[0] = tf.transform.translation.x;
      self_center[1] = tf.transform.translation.y;
      platform_z = tf.transform.translation.z;
      self_center[2] = platform_z;
      platform_ok = platformZUsable(platform_z);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "拿不到 %s->%s 的 TF（%s）：本帧不做高度过滤，但也不发布点云",
        gravity_frame_.c_str(), base_frame_.c_str(), ex.what());
    }

    if (!platform_ok) {
      ++skipped_frames_;
      publishDiagnostics(msg.header.stamp, FilterStats{}, 0.0, false);
      return;
    }

    Cloud::Ptr input(new Cloud);
    pcl::fromROSMsg(msg, *input);

    // 点云已按 TF 转到重力系，自车不再位于原点：把它的真实位置传进去
    FilterParams params = params_;
    params.self_center = self_center;
    const auto result = filterCloud(*input, params, platform_z);

    const auto elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    timing_.add(elapsed_ms);

    if (result.cloud->empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "过滤后点云为空（输入 %zu 点），不发布", result.stats.input_points);
      publishDiagnostics(msg.header.stamp, result.stats, elapsed_ms, false);
      return;
    }

    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*result.cloud, out);
    out.header = msg.header;
    out.header.frame_id = msg.header.frame_id;  // 保持原始坐标系，由下游转换
    pub_cloud_->publish(out);

    publishDiagnostics(msg.header.stamp, result.stats, elapsed_ms, true);
  }

  void publishDiagnostics(
    const builtin_interfaces::msg::Time & stamp, const FilterStats & stats,
    double elapsed_ms, bool published)
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = stamp;
    array.header.frame_id = gravity_frame_;

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "relocalization_cloud_filter";
    status.hardware_id = base_frame_;
    status.level = published ?
      diagnostic_msgs::msg::DiagnosticStatus::OK :
      diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = published ? "filtered" : "skipped";
    if (!stats.ceiling_filter_active) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = published ? "filtered (ceiling filter OFF)" : "skipped";
    }

    auto kv = [&status](const std::string & key, double value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = std::to_string(value);
        status.values.push_back(item);
      };

    kv("input_points", static_cast<double>(stats.input_points));
    kv("output_points", static_cast<double>(stats.output_points));
    kv("removed_non_finite", static_cast<double>(stats.removed_non_finite));
    kv("removed_self", static_cast<double>(stats.removed_self));
    kv("removed_height", static_cast<double>(stats.removed_height));
    kv("removed_range", static_cast<double>(stats.removed_range));
    kv("ceiling_filter_active", stats.ceiling_filter_active ? 1.0 : 0.0);
    kv("platform_z_invalid", stats.platform_z_invalid ? 1.0 : 0.0);
    kv("skipped_frames", static_cast<double>(skipped_frames_));
    kv("filter_ms", elapsed_ms);
    kv("filter_ms_p50", timing_.p50());
    kv("filter_ms_p95", timing_.p95());
    kv("filter_ms_p99", timing_.p99());

    array.status.push_back(status);
    pub_diag_->publish(array);
  }

  std::string input_topic_, output_topic_, gravity_frame_, base_frame_;
  double tf_timeout_sec_ = 0.05;
  FilterParams params_;
  std::size_t skipped_frames_ = 0;
  TimingStats timing_{200};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_diag_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
};

}  // namespace relocalization
}  // namespace nvwa

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<nvwa::relocalization::RelocalizationFilterNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("relocalization_cloud_filter"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

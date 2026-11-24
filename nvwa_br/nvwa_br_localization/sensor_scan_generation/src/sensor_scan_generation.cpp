// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "sensor_scan_generation/sensor_scan_generation.hpp"

#include <algorithm>
#include <chrono>

#include "pcl_ros/transforms.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sensor_scan_generation
{

SensorScanGenerationNode::SensorScanGenerationNode(const rclcpp::NodeOptions & options)
: Node("sensor_scan_generation", options)
{
  this->declare_parameter<std::string>("lidar_frame", "");
  this->declare_parameter<std::string>("base_frame", "");
  this->declare_parameter<std::string>("robot_base_frame", "");
  this->declare_parameter("tf_republish_enabled", true);
  this->declare_parameter("tf_republish_period_ms", 50);
  this->declare_parameter("tf_publish_lookahead", 0.05);

  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("tf_republish_enabled", tf_republish_enabled_);
  this->get_parameter("tf_republish_period_ms", tf_republish_period_ms_);
  this->get_parameter("tf_publish_lookahead", tf_publish_lookahead_);
  tf_republish_period_ms_ = std::max(tf_republish_period_ms_, 10);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  pub_laser_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("sensor_scan", 2);
  pub_chassis_odometry_ = this->create_publisher<nav_msgs::msg::Odometry>("odometry", 2);

  rmw_qos_profile_t qos_profile = {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    1,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    RMW_QOS_DEADLINE_DEFAULT,
    RMW_QOS_LIFESPAN_DEFAULT,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
    false};

  odometry_sub_.subscribe(this, "lidar_odometry", qos_profile);
  laser_cloud_sub_.subscribe(this, "registered_scan", qos_profile);

  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(100), odometry_sub_, laser_cloud_sub_);
  sync_->registerCallback(
    std::bind(
      &SensorScanGenerationNode::laserCloudAndOdometryHandler, this, std::placeholders::_1,
      std::placeholders::_2));

  if (tf_republish_enabled_) {
    tf_republish_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(tf_republish_period_ms_),
      std::bind(&SensorScanGenerationNode::publishLatestTransform, this));
  }
}

void SensorScanGenerationNode::laserCloudAndOdometryHandler(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odometry_msg,
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & pcd_msg)
{
  tf2::Transform tf_lidar_to_chassis;
  tf2::Transform tf_lidar_to_robot_base;
  tf2::Transform tf_odom_to_chassis;
  tf2::Transform tf_odom_to_robot_base;
  tf2::Transform tf_odom_to_lidar;

  // 关键：雷达->底盘/云台的 TF 查不到时，绝不能拿 identity 顶替。
  // identity 会让 odom->base 和云台姿态整体错位，进而让 costmap 把机器人自己判成碰撞、
  // 让底盘速度补偿方向错误（现场表现就是“乱跑 + 点云漂移”）。
  if (
    !lookupTransform(lidar_frame_, base_frame_, pcd_msg->header.stamp, tf_lidar_to_chassis) ||
    !lookupTransform(
      lidar_frame_, robot_base_frame_, pcd_msg->header.stamp, tf_lidar_to_robot_base)) {
    ++tf_skip_count_;
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "雷达与底盘/云台之间的 TF 不可用，已连续跳过 %d 帧（不发布错误的 odom->base / sensor_scan）",
      tf_skip_count_);
    return;
  }
  tf_skip_count_ = 0;

  tf2::fromMsg(odometry_msg->pose.pose, tf_odom_to_lidar);

  tf_odom_to_chassis = tf_odom_to_lidar * tf_lidar_to_chassis;
  tf_odom_to_robot_base = tf_odom_to_lidar * tf_lidar_to_robot_base;

  {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    latest_odom_to_chassis_ = tf_odom_to_chassis;
    odom_frame_id_ = odometry_msg->header.frame_id;
    has_latest_ = true;
  }

  publishTransform(
    tf_odom_to_chassis, odometry_msg->header.frame_id, base_frame_, pcd_msg->header.stamp);
  publishOdometry(
    tf_odom_to_robot_base, odometry_msg->header.frame_id, robot_base_frame_, pcd_msg->header.stamp);

  sensor_msgs::msg::PointCloud2 out;
  pcl_ros::transformPointCloud(lidar_frame_, tf_odom_to_lidar.inverse(), *pcd_msg, out);
  pub_laser_cloud_->publish(out);
}

bool SensorScanGenerationNode::lookupTransform(
  const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & time,
  tf2::Transform & out)
{
  const auto try_once = [&](
                          const tf2::TimePoint & t, double timeout, tf2::Transform & result,
                          double * stamp_seconds) -> bool {
    try {
      const auto transform_stamped = tf_buffer_->lookupTransform(
        target_frame, source_frame, t, tf2::durationFromSec(timeout));
      tf2::fromMsg(transform_stamped.transform, result);
      if (stamp_seconds != nullptr) {
        *stamp_seconds = rclcpp::Time(transform_stamped.header.stamp).seconds();
      }
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  };

  // 1) 先按点云时间戳精确查（正常路径）
  if (try_once(tf2::timeFromSec(time.seconds()), 0.02, out, nullptr)) {
    return true;
  }

  // 2) 扫描时刻没有数据（机器人 TF 发布比点云慢）时，退回“最新可用变换”：
  //    只要云台是静止的，最新值和扫描时刻的值完全等价；即使云台在动，
  //    也只差几十~几百毫秒，远好于 identity。
  double tf_stamp = 0.0;
  if (try_once(tf2::TimePointZero, 0.1, out, &tf_stamp)) {
    const double lag = time.seconds() - tf_stamp;
    if (lag > 0.5) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "TF %s <- %s 比点云滞后 %.2f s，已改用最新可用变换（机器人 TF 发布跟不上点云）",
        target_frame.c_str(), source_frame.c_str(), lag);
    } else {
      RCLCPP_DEBUG(
        this->get_logger(), "TF %s <- %s 滞后 %.3f s，已用最新可用变换", target_frame.c_str(),
        source_frame.c_str(), lag);
    }
    return true;
  }

  return false;
}

void SensorScanGenerationNode::publishTransform(
  const tf2::Transform & transform, const std::string & parent_frame,
  const std::string & child_frame, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = stamp;
  transform_msg.header.frame_id = parent_frame;
  transform_msg.child_frame_id = child_frame;
  transform_msg.transform = tf2::toMsg(transform);
  br_->sendTransform(transform_msg);
}

void SensorScanGenerationNode::publishLatestTransform()
{
  tf2::Transform transform;
  std::string parent_frame;
  {
    std::lock_guard<std::mutex> lock(tf_mutex_);
    if (!has_latest_ || odom_frame_id_.empty() || base_frame_.empty()) {
      return;
    }
    transform = latest_odom_to_chassis_;
    parent_frame = odom_frame_id_;
  }

  // odom->base 的值在两帧扫描之间是不变的，用 now()+lookahead 补发，可保证
  // 下游按 now() 查 map->base 时整条链（map->odom、odom->base、base->fake）都有数据。
  rclcpp::Time stamp = this->now() + rclcpp::Duration::from_seconds(tf_publish_lookahead_);
  if (has_published_ && stamp <= last_published_stamp_) {
    stamp = last_published_stamp_ + rclcpp::Duration(0, 1);
  }
  last_published_stamp_ = stamp;
  has_published_ = true;

  publishTransform(transform, parent_frame, base_frame_, stamp);
}

void SensorScanGenerationNode::publishOdometry(
  const tf2::Transform & transform, std::string parent_frame, const std::string & child_frame,
  const rclcpp::Time & stamp)
{
  nav_msgs::msg::Odometry out;
  out.header.stamp = stamp;
  out.header.frame_id = parent_frame;
  out.child_frame_id = child_frame;

  const auto & origin = transform.getOrigin();
  out.pose.pose.position.x = origin.x();
  out.pose.pose.position.y = origin.y();
  out.pose.pose.position.z = origin.z();
  out.pose.pose.orientation = tf2::toMsg(transform.getRotation());

  static tf2::Transform previous_transform;
  static auto previous_time = std::chrono::steady_clock::now();
  const auto current_time = std::chrono::steady_clock::now();

  const double dt =
    std::chrono::duration_cast<std::chrono::nanoseconds>(current_time - previous_time).count() *
    1e-9;

  if (dt > 0) {
    const auto linear_velocity = (transform.getOrigin() - previous_transform.getOrigin()) / dt;

    const tf2::Quaternion q_diff =
      transform.getRotation() * previous_transform.getRotation().inverse();
    const auto angular_velocity = q_diff.getAxis() * q_diff.getAngle() / dt;

    out.twist.twist.linear.x = linear_velocity.x();
    out.twist.twist.linear.y = linear_velocity.y();
    out.twist.twist.linear.z = linear_velocity.z();
    out.twist.twist.angular.x = angular_velocity.x();
    out.twist.twist.angular.y = angular_velocity.y();
    out.twist.twist.angular.z = angular_velocity.z();
  }

  previous_transform = transform;
  previous_time = current_time;

  pub_chassis_odometry_->publish(out);
}

}  // namespace sensor_scan_generation

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(sensor_scan_generation::SensorScanGenerationNode)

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

#include "fake_vel_transform/fake_vel_transform.hpp"

#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fake_vel_transform
{

constexpr double EPSILON = 1e-5;
constexpr double CONTROLLER_TIMEOUT = 0.5; // 控制器超时时间

FakeVelTransform::FakeVelTransform(const rclcpp::NodeOptions & options)
: Node("fake_vel_transform", options)
{
  RCLCPP_INFO(get_logger(), "Start FakeVelTransform!");

  this->declare_parameter<std::string>("robot_base_frame", "gimbal_link");
  this->declare_parameter<std::string>("base_frame", "base_footprint");
  this->declare_parameter<std::string>("fake_robot_base_frame", "gimbal_link_fake");
  this->declare_parameter<std::string>("odom_topic", "odom");
  this->declare_parameter<std::string>("local_plan_topic", "local_plan");
  this->declare_parameter<std::string>("cmd_spin_topic", "cmd_spin");
  this->declare_parameter<std::string>("input_cmd_vel_topic", "");
  this->declare_parameter<std::string>("output_cmd_vel_topic", "");
  this->declare_parameter<float>("init_spin_speed", 0.0);
  this->declare_parameter("use_relative_gimbal_yaw", true);
  this->declare_parameter("tf_publish_lookahead", 0.05);

  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("fake_robot_base_frame", fake_robot_base_frame_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("local_plan_topic", local_plan_topic_);
  this->get_parameter("cmd_spin_topic", cmd_spin_topic_);
  this->get_parameter("input_cmd_vel_topic", input_cmd_vel_topic_);
  this->get_parameter("output_cmd_vel_topic", output_cmd_vel_topic_);
  this->get_parameter("init_spin_speed", spin_speed_);
  this->get_parameter("use_relative_gimbal_yaw", use_relative_gimbal_yaw_);
  this->get_parameter("tf_publish_lookahead", tf_publish_lookahead_);

  // rclcpp::Time 的默认构造使用系统时钟；而 use_sim_time=true 时 now()
  // 使用 ROS 仿真时钟。必须在构造函数中用同一个 clock 初始化，否则第一帧
  // odometry 到来时做 now() - last_controller_activate_time_ 会抛出
  // "can't subtract times with different time sources"，节点直接退出。
  last_controller_activate_time_ = this->get_clock()->now();

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);//创建TF发布器
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  cmd_vel_chassis_pub_ =//创建速度发布器
    this->create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 1);

  cmd_spin_sub_ = this->create_subscription<example_interfaces::msg::Float32>(//订阅旋转命令
    cmd_spin_topic_, 1, std::bind(&FakeVelTransform::cmdSpinCallback, this, std::placeholders::_1));
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    input_cmd_vel_topic_, 10,//订阅导航速度
    std::bind(&FakeVelTransform::cmdVelCallback, this, std::placeholders::_1));

  odom_sub_filter_.subscribe(this, odom_topic_);//订阅odom
  local_plan_sub_filter_.subscribe(this, local_plan_topic_);//订阅local_plan
  odom_sub_filter_.registerCallback(//注册回调
    std::bind(&FakeVelTransform::odometryCallback, this, std::placeholders::_1));
  local_plan_sub_filter_.registerCallback(
    std::bind(&FakeVelTransform::localPlanCallback, this, std::placeholders::_1));

  // In Navigation2 Humble release, the velocity is published by the controller without timestamped.
  // We consider the velocity is published at the same time as local_plan.
  // Therefore, we use ApproximateTime policy to synchronize `cmd_vel` and `odometry`.
  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(//时间同步
    SyncPolicy(100), odom_sub_filter_, local_plan_sub_filter_);
  sync_->registerCallback(
    std::bind(&FakeVelTransform::syncCallback, this, std::placeholders::_1, std::placeholders::_2));

  // 50Hz Timer to send transform from `robot_base_frame` to `fake_robot_base_frame`
  timer_ = this->create_wall_timer(//定时发布TF
    std::chrono::milliseconds(20), std::bind(&FakeVelTransform::publishTransform, this));
}

void FakeVelTransform::cmdSpinCallback(const example_interfaces::msg::Float32::SharedPtr msg)
{
  spin_speed_ = msg->data;
}

void FakeVelTransform::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{            //从机器人姿态得到当前yaw。
  // NOTE: Haven't synced with local_plan
  if ((this->get_clock()->now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) {
    current_robot_base_angle_ = tf2::getYaw(msg->pose.pose.orientation);
    updateChassisAngle(current_robot_base_angle_);
  }
}

void FakeVelTransform::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{//处理导航速度
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  const bool is_zero_vel = std::abs(msg->linear.x) < EPSILON && std::abs(msg->linear.y) < EPSILON &&
                           std::abs(msg->angular.z) < EPSILON;
  if (
    is_zero_vel ||
    (this->get_clock()->now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) {
    // If received velocity cannot be synchronized, publish it directly
    auto aft_tf_vel = transformVelocity(msg, current_chassis_angle_);
    cmd_vel_chassis_pub_->publish(aft_tf_vel);
  } else {
    latest_cmd_vel_ = msg;
  }
}

void FakeVelTransform::localPlanCallback(const nav_msgs::msg::Path::ConstSharedPtr & /*msg*/)
{
  // Consider nav2_controller_server is activated when receiving local_plan
  last_controller_activate_time_ = this->get_clock()->now();//收到local_plan,说明Nav2正在控制
}

void FakeVelTransform::syncCallback(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odom_msg,
  const nav_msgs::msg::Path::ConstSharedPtr & /*local_plan_msg*/)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  geometry_msgs::msg::Twist::SharedPtr current_cmd_vel;//取最新速度
  {
    if (!latest_cmd_vel_) 
    {
      return;
    }
    current_cmd_vel = latest_cmd_vel_;
  }

  current_robot_base_angle_ = tf2::getYaw(odom_msg->pose.pose.orientation);//取机器人角度
  updateChassisAngle(current_robot_base_angle_);
  const float yaw_diff = static_cast<float>(current_chassis_angle_);
  geometry_msgs::msg::Twist aft_tf_vel = transformVelocity(current_cmd_vel, yaw_diff);//进行坐标转换

  cmd_vel_chassis_pub_->publish(aft_tf_vel);//给底盘发cmd_vel
}

void FakeVelTransform::updateChassisAngle(double gimbal_world_angle)
{
  // GICP/Nav2 使用的是 gimbal_yaw_fake。底盘自转而云台稳定时，gimbal 的世界朝向
  // 接近不变；若直接拿该角度去变换速度，就会把世界系速度错误地当作底盘系速度，
  // 表现为“底盘一转，车就横飘”。用 base_footprint <- gimbal_yaw 的相对 yaw 恢复
  // 底盘世界朝向：yaw_base = yaw_gimbal - yaw(gimbal relative to base)。
  current_chassis_angle_ = gimbal_world_angle;
  if (!use_relative_gimbal_yaw_ || base_frame_.empty() || robot_base_frame_.empty()) {
    return;
  }

  try {
    const auto transform = tf_buffer_->lookupTransform(
      base_frame_, robot_base_frame_, tf2::TimePointZero);
    const double gimbal_relative_to_base = tf2::getYaw(transform.transform.rotation);
    current_chassis_angle_ = gimbal_world_angle - gimbal_relative_to_base;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "无法取得 %s <- %s 的相对 yaw，暂按云台 yaw 变换速度: %s",
      base_frame_.c_str(), robot_base_frame_.c_str(), ex.what());
  }
}

void FakeVelTransform::publishTransform()
{
  geometry_msgs::msg::TransformStamped t;  //发布TransformStamped
  // 时间戳取 now()+lookahead：本 TF 的值只在收到新 odom 时变化，
  // 提前一点点发布可以保证 Nav2 按 now() 查询时不会外插失败。
  rclcpp::Time stamp = this->get_clock()->now() + rclcpp::Duration::from_seconds(tf_publish_lookahead_);
  if (has_published_ && stamp <= last_published_stamp_) {
    stamp = last_published_stamp_ + rclcpp::Duration(0, 1);
  }
  last_published_stamp_ = stamp;
  has_published_ = true;
  t.header.stamp = stamp;                 //时间
  t.header.frame_id = robot_base_frame_;  //父坐标系
  t.child_frame_id = fake_robot_base_frame_;  //子坐标系
  tf2::Quaternion q;
  q.setRPY(0, 0, -current_robot_base_angle_);  //设置旋转
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}

geometry_msgs::msg::Twist FakeVelTransform::transformVelocity(
  const geometry_msgs::msg::Twist::SharedPtr & twist, float yaw_diff)
{
  geometry_msgs::msg::Twist aft_tf_vel;
  aft_tf_vel.angular.z = twist->angular.z + spin_speed_;
  aft_tf_vel.linear.x = twist->linear.x * cos(yaw_diff) + twist->linear.y * sin(yaw_diff);
  aft_tf_vel.linear.y = -twist->linear.x * sin(yaw_diff) + twist->linear.y * cos(yaw_diff);
  return aft_tf_vel;
}

}  // namespace fake_vel_transform

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransform)
//把Nav2给的速度从 fake frame 转回真实底盘 frame
//发布 gimbal_yaw → gimbal_yaw_fake，让Nav2可以在云台旋转情况下正常规划

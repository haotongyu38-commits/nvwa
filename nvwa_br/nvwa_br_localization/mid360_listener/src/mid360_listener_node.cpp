#include <chrono>
#include <cstdint>
#include <memory>

#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

using namespace std::chrono_literals;

class Mid360Listener : public rclcpp::Node
{
public:
  Mid360Listener()
  : Node("mid360_listener"), lidar_frames_(0), imu_frames_(0)
  {
    const auto sensor_qos = rclcpp::SensorDataQoS();

    lidar_sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      "/livox/lidar", sensor_qos,
      [this](const livox_ros_driver2::msg::CustomMsg::SharedPtr msg) {
        ++lidar_frames_;
        last_lidar_ = msg;
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/livox/imu", sensor_qos,
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
        ++imu_frames_;
        last_imu_ = msg;
      });

    timer_ = create_wall_timer(1s, [this]() {print_status();});
    RCLCPP_INFO(get_logger(), "Listening: /livox/lidar and /livox/imu");
  }

private:
  void print_status()
  {
    if (last_lidar_) {
      if (!last_lidar_->points.empty()) {
        const auto & p = last_lidar_->points.front();
        RCLCPP_INFO(
          get_logger(),
          "LiDAR: %lu msg/s, points=%u, frame=%s, first=(%.3f, %.3f, %.3f), reflectivity=%u",
          static_cast<unsigned long>(lidar_frames_), last_lidar_->point_num,
          last_lidar_->header.frame_id.c_str(), p.x, p.y, p.z,
          static_cast<unsigned int>(p.reflectivity));
      } else {
        RCLCPP_WARN(get_logger(), "LiDAR: %lu msg/s, but points are empty",
          static_cast<unsigned long>(lidar_frames_));
      }
    } else {
      RCLCPP_WARN(get_logger(), "No /livox/lidar message received");
    }

    if (last_imu_) {
      RCLCPP_INFO(
        get_logger(),
        "IMU: %lu msg/s, acc=(%.3f, %.3f, %.3f), gyro=(%.3f, %.3f, %.3f)",
        static_cast<unsigned long>(imu_frames_),
        last_imu_->linear_acceleration.x,
        last_imu_->linear_acceleration.y,
        last_imu_->linear_acceleration.z,
        last_imu_->angular_velocity.x,
        last_imu_->angular_velocity.y,
        last_imu_->angular_velocity.z);
    } else {
      RCLCPP_WARN(get_logger(), "No /livox/imu message received");
    }

    lidar_frames_ = 0;
    imu_frames_ = 0;
  }

  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  livox_ros_driver2::msg::CustomMsg::SharedPtr last_lidar_;
  sensor_msgs::msg::Imu::SharedPtr last_imu_;
  std::uint64_t lidar_frames_;
  std::uint64_t imu_frames_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Mid360Listener>());
  rclcpp::shutdown();
  return 0;
}

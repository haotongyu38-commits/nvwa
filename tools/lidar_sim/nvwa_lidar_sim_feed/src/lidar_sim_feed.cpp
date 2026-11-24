// 合成 Livox MID-360 数据注入器。
//
// 用途：在没有实车、没有 rosbag 的机器上验证「CustomMsg 点云 + IMU → point_lio → 里程计」
// 这条链路的**代码路径**是否打通，并给出静止漂移这个可量化指标。
//
// 边界（必须诚实）：
//   * 合成几何 = 一个静态长方体房间，不是赛场环境；
//   * 因此它只能证明「链路能跑、静止时不解算出发散轨迹」，
//     不能证明真实环境下的定位精度 —— 精度在验收矩阵里必须保持 UNKNOWN。
//
// 输出（与 livox_ros_driver2 xfer_format=1 一致，point_lio 直接吃）：
//   <lidar_topic>  livox_ros_driver2/msg/CustomMsg
//   <imu_topic>    sensor_msgs/msg/Imu
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace std::chrono_literals;

namespace {

// 确定性伪随机（不用 std::random 是为了每次跑出完全相同的点序，便于复现）
struct Lcg {
  uint64_t s{0x2545F4914F6CDD1DULL};
  double next() {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return double(s >> 11) / double(1ULL << 53);
  }
};

}  // namespace

class LidarSimFeed final : public rclcpp::Node {
 public:
  LidarSimFeed() : Node("lidar_sim_feed") {
    lidar_topic_ = declare_parameter<std::string>("lidar_topic", "livox/lidar");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "livox/imu");
    frame_id_ = declare_parameter<std::string>("frame_id", "livox_frame");
    scan_rate_hz_ = declare_parameter<double>("scan_rate_hz", 10.0);
    imu_rate_hz_ = declare_parameter<double>("imu_rate_hz", 200.0);
    points_per_frame_ = declare_parameter<int>("points_per_frame", 8000);
    room_x_ = declare_parameter<double>("room_x_m", 10.0);
    room_y_ = declare_parameter<double>("room_y_m", 10.0);
    ceiling_z_ = declare_parameter<double>("ceiling_z_m", 2.5);
    floor_z_ = declare_parameter<double>("floor_z_m", -0.6);
    imu_gravity_ = declare_parameter<double>("imu_gravity", 9.81);

    lidar_pub_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(lidar_topic_, 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, 50);

    const auto scan_period = std::chrono::duration<double>(1.0 / scan_rate_hz_);
    const auto imu_period = std::chrono::duration<double>(1.0 / imu_rate_hz_);
    scan_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(scan_period),
        [this]() { publishScan(); });
    imu_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(imu_period),
        [this]() { publishImu(); });

    // 预生成一帧的静态房间点（传感器在原点不动，房间固定 → 每帧几何相同，
    // 但点的**顺序**按帧号旋转，模拟 MID-360 非重复扫描。）
    buildRoom();

    RCLCPP_INFO(get_logger(),
                "合成雷达已启动: %s (%.0f Hz, %zu 点/帧) + %s (%.0f Hz)；"
                "静止假设，房间 %.1fx%.1f m",
                lidar_topic_.c_str(), scan_rate_hz_, room_points_.size(),
                imu_topic_.c_str(), imu_rate_hz_, room_x_, room_y_);
  }

 private:
  struct P3 {
    float x, y, z;
  };

  void buildRoom() {
    Lcg rng;
    const float hx = float(room_x_ / 2.0), hy = float(room_y_ / 2.0);
    const float z0 = float(floor_z_), z1 = float(ceiling_z_);
    const size_t n = size_t(points_per_frame_);
    room_points_.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      const double u = rng.next(), v = rng.next();
      // 墙上 4 面 + 地面 + 天花，按权重分配，构成长方体房间
      const int face = int(rng.next() * 6.0);
      switch (face) {
        case 0: room_points_.push_back({hx, float(-hy + 2 * hy * u), float(z0 + (z1 - z0) * v)}); break;
        case 1: room_points_.push_back({-hx, float(-hy + 2 * hy * u), float(z0 + (z1 - z0) * v)}); break;
        case 2: room_points_.push_back({float(-hx + 2 * hx * u), hy, float(z0 + (z1 - z0) * v)}); break;
        case 3: room_points_.push_back({float(-hx + 2 * hx * u), -hy, float(z0 + (z1 - z0) * v)}); break;
        case 4: room_points_.push_back({float(-hx + 2 * hx * u), float(-hy + 2 * hy * v), z0}); break;
        default: room_points_.push_back({float(-hx + 2 * hx * u), float(-hy + 2 * hy * v), z1}); break;
      }
    }
  }

  void publishScan() {
    const auto stamp = now();
    livox_ros_driver2::msg::CustomMsg msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    msg.timebase = uint64_t(stamp.nanoseconds());
    msg.lidar_id = 0;
    msg.point_num = uint32_t(room_points_.size());
    msg.points.resize(room_points_.size());
    // 一帧的时间跨度 = 1/扫描频率，按点序线性铺开（point_lio timestamp_unit=3 即纳秒）
    const double span_ns = 1e9 / scan_rate_hz_;
    const size_t n = room_points_.size();
    for (size_t i = 0; i < n; ++i) {
      const size_t src = (i + frame_index_ * 733) % n;  // 帧间轮转，模拟非重复扫描
      auto& p = msg.points[i];
      p.offset_time = uint32_t(double(i) / double(n) * span_ns);
      p.x = room_points_[src].x;
      p.y = room_points_[src].y;
      p.z = room_points_[src].z;
      p.reflectivity = 80;
      p.tag = 0;
      p.line = uint8_t(i % 4);
    }
    lidar_pub_->publish(msg);
    ++frame_index_;
  }

  void publishImu() {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = now();
    imu.header.frame_id = frame_id_;
    imu.orientation.w = 1.0;
    imu.orientation_covariance[0] = 1e-6;
    imu.orientation_covariance[4] = 1e-6;
    imu.orientation_covariance[8] = 1e-6;
    // 静止：只有重力，z 向上为正（点云 z 向上，与 point_lio gravity_init=[0,0,-9.81] 对应）
    imu.linear_acceleration.x = 0.0;
    imu.linear_acceleration.y = 0.0;
    imu.linear_acceleration.z = imu_gravity_;
    imu.linear_acceleration_covariance[0] = 1e-4;
    imu.linear_acceleration_covariance[4] = 1e-4;
    imu.linear_acceleration_covariance[8] = 1e-4;
    imu.angular_velocity.x = 0.0;
    imu.angular_velocity.y = 0.0;
    imu.angular_velocity.z = 0.0;
    imu.angular_velocity_covariance[0] = 1e-6;
    imu.angular_velocity_covariance[4] = 1e-6;
    imu.angular_velocity_covariance[8] = 1e-6;
    imu_pub_->publish(imu);
  }

  std::string lidar_topic_, imu_topic_, frame_id_;
  double scan_rate_hz_{10.0}, imu_rate_hz_{200.0}, imu_gravity_{9.81};
  int points_per_frame_{8000};
  double room_x_{10.0}, room_y_{10.0}, ceiling_z_{2.5}, floor_z_{-0.6};
  size_t frame_index_{0};
  std::vector<P3> room_points_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::TimerBase::SharedPtr scan_timer_, imu_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarSimFeed>());
  rclcpp::shutdown();
  return 0;
}

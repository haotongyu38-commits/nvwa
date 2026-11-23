#include "nvwa_br_detector/node.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <cstring>
#include <gtest/gtest.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <thread>

using namespace std::chrono_literals;
using Node = nvwa::detector::MeicVisionNode;
using Msg = nvwa_interfaces::msg::StoneDetectionArray;
using Obs = nvwa_interfaces::msg::StoneObservationArray;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;

TEST(StoneTransfer, SyntheticRgbdThroughRequestTopic) {
  if (!rclcpp::ok())
    rclcpp::init(0, nullptr);
  // 标定/域验证现在是**证据化**门控：光把布尔参数设 true 会被降级为未验证
  // （这正是修复的目标——布尔不能单独点亮 grasp_ready）。本用例显式提供两份
  // 证据文件，并让文件内容与相机序列号、模型 SHA 对得上，从而走通"证据齐备"路径。
  const auto evidence_dir = std::filesystem::temp_directory_path() / "nvwa_stone_evidence";
  std::filesystem::create_directories(evidence_dir);
  const auto calibration_file = evidence_dir / "calibration.json";
  const auto validation_file = evidence_dir / "validation.json";
  const std::string model_sha =
      "19c554956bdfaad1fca6989d13962e8153b8b2b5a0fd2c9c5feaf49d3c560179";
  const std::string serial = "000123456789";
  { std::ofstream(calibration_file) << "{\"camera_serial\": \"" << serial
      << "\", \"reprojection_rms_px\": 0.31}"; }
  { std::ofstream(validation_file) << "{\"model_sha256\": \"" << model_sha
      << "\", \"dataset\": \"synthetic\"}"; }

  rclcpp::NodeOptions options;
  options.parameter_overrides(
      {rclcpp::Parameter("stone_enabled", true), rclcpp::Parameter("stone_calibrated", true),
       rclcpp::Parameter("stone_domain_validated", true),
       rclcpp::Parameter("stone_camera_serial", serial),
       rclcpp::Parameter("stone_sha256", model_sha),
       rclcpp::Parameter("stone_calibration_evidence", calibration_file.string()),
       rclcpp::Parameter("stone_validation_evidence", validation_file.string()),
       rclcpp::Parameter("head_frame", "stone_optical"), rclcpp::Parameter("scan_idle_hz", 50.),
       rclcpp::Parameter("scan_boost_hz", 50.)});
  auto detector = std::make_shared<Node>(options);
  auto source = std::make_shared<rclcpp::Node>("stone_test_source");
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(detector);
  exec.add_node(source);
  auto spin = [&](auto duration) {
    const auto end = std::chrono::steady_clock::now() + duration;
    do {
      exec.spin_some();
      std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < end);
  };
  auto rgb = source->create_publisher<Image>("/nuwa/camera_head/rgb", 2);
  auto depth = source->create_publisher<Image>("/nuwa/camera_head/depth", 2);
  auto info = source->create_publisher<Info>("/nuwa/camera_head/camera_info", 2);
  auto proposals = source->create_publisher<Msg>("/nuwa/vision/stone/detections", 2);
  auto requests = source->create_publisher<std_msgs::msg::String>("/nuwa/vision/request", 2);
  Obs::ConstSharedPtr observed;
  auto sub = source->create_subscription<Obs>("/nuwa/vision/stone/observations", 2,
                                              [&](Obs::ConstSharedPtr m) { observed = m; });
  spin(300ms);
  auto sample = [&](std::vector<double> xs, double radius, double depth_shift, double age,
                    bool partial) {
    observed.reset();
    const auto stamp = source->now() - rclcpp::Duration::from_seconds(age);
    Image image;
    image.header.stamp = stamp;
    image.header.frame_id = "stone_optical";
    image.width = 320;
    image.height = 240;
    image.encoding = "bgr8";
    image.step = 960;
    image.data.resize(960 * 240);
    Info k;
    k.header = image.header;
    k.width = 320;
    k.height = 240;
    k.k = {300, 0, 160, 0, 300, 120, 0, 0, 1};
    Msg boxes;
    boxes.header = image.header;
    boxes.width = 320;
    boxes.height = 240;
    boxes.camera_id = "head";
    boxes.reason = xs.empty() ? "NO_DETECTION" : "OK";
    boxes.model_id = "19c554956bdfaad1fca6989d13962e8153b8b2b5a0fd2c9c5feaf49d3c560179";
    Image d = image;
    d.header.stamp = stamp + rclcpp::Duration::from_seconds(depth_shift);
    d.encoding = "32FC1";
    d.step = 1280;
    d.data.resize(1280 * 240);
    std::vector<float> surface(320 * 240, 2.0f);
    for (double cx : xs) {
      for (int y = 0; y < 240; ++y)
        for (int x = 0; x < 320; ++x) {
          const double a = (x - 160) / 300., b = (y - 120) / 300., dot = 1 + a * cx,
                       norm = 1 + a * a + b * b;
          const double disc = dot * dot - norm * (1 + cx * cx - radius * radius);
          if (disc >= 0 && (!partial || (x > 160 && y < 120)))
            surface[y * 320 + x] = (dot - std::sqrt(disc)) / norm;
        }
      nvwa_interfaces::msg::StoneDetection item;
      item.model_id = boxes.model_id;
      const float u = 160 + cx * 300;
      item.bbox_xyxy = {u - 33, 87, u + 33, 153};
      item.confidence = .99;
      item.detection_id = boxes.items.size();
      boxes.items.push_back(item);
    }
    std::memcpy(d.data.data(), surface.data(), d.data.size());
    info->publish(k);
    rgb->publish(image);
    depth->publish(d);
    proposals->publish(boxes);
    spin(5ms);
    std_msgs::msg::String req;
    req.data = R"({"kind":"STONE_TRANSFER","zone":"transfer_01","timeout_ms":300})";
    requests->publish(req);
    auto end = std::chrono::steady_clock::now() + 350ms;
    while (!observed && std::chrono::steady_clock::now() < end)
      spin(1ms);
    // Respect the normal 5 requests/s admission policy. Each sample has a new capture.
    std::this_thread::sleep_for(202ms);
  };
  sample({0}, .105, 0, 0, false);
  ASSERT_TRUE(observed);
  ASSERT_EQ(observed->items.size(), 1u) << observed->reason;
  auto first = observed->items.front();
  EXPECT_EQ(first.reason, "NO_TF");
  EXPECT_FALSE(first.pose_valid);
  EXPECT_NEAR(first.center.z, 1., .003);
  EXPECT_NEAR(first.measured_radius_m, .105, .0015);
  tf2_ros::StaticTransformBroadcaster tf(source);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = source->now();
  t.header.frame_id = "base_link";
  t.child_frame_id = "stone_optical";
  t.transform.translation.z = .2;
  t.transform.rotation.w = 1;
  tf.sendTransform(t);
  spin(100ms);
  std::string left, right;
  for (int i = 0; i < 3; ++i) {
    const bool reverse = i == 1;
    sample(reverse ? std::vector<double>{.18, -.18} : std::vector<double>{-.18, .18}, .105, 0, 0,
           false);
    ASSERT_TRUE(observed);
    ASSERT_EQ(observed->items.size(), 2u) << observed->reason;
    const auto &a = observed->items[reverse ? 1 : 0];
    const auto &b = observed->items[reverse ? 0 : 1];
    ASSERT_TRUE(a.pose_valid) << a.reason;
    ASSERT_TRUE(b.pose_valid) << b.reason;
    EXPECT_NEAR(a.center.z, 1.2, .003);
    if (i == 0) {
      left = a.instance_id;
      right = b.instance_id;
      EXPECT_NE(left, right);
    }
    EXPECT_EQ(left, a.instance_id);
    EXPECT_EQ(right, b.instance_id);
    EXPECT_EQ(a.track_stable, i == 2);
    EXPECT_FALSE(a.grasp_ready);
  }
  sample({}, .105, 0, 0, false);
  ASSERT_TRUE(observed);
  EXPECT_EQ(observed->reason, "NO_DETECTION");
  sample({0}, .105, -.08, 0, false);
  ASSERT_TRUE(observed);
  EXPECT_EQ(observed->reason, "RGBD_UNSYNCED");
  sample({0}, .105, 0, .16, false);
  ASSERT_TRUE(observed);
  EXPECT_EQ(observed->reason, "FACT_STALE");
  sample({0}, .105, 0, 0, true);
  ASSERT_TRUE(observed);
  ASSERT_EQ(observed->items.size(), 1u);
  EXPECT_FALSE(observed->items.front().pose_valid);
  sample({0}, .08, 0, 0, false);
  ASSERT_TRUE(observed);
  ASSERT_EQ(observed->items.size(), 1u);
  EXPECT_FALSE(observed->items.front().pose_valid);
}

#include "nvwa_br_bringup/calib_extrinsics.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iostream>
#include <memory>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "nvwa_br_bringup/args.hpp"
#include "nvwa_br_bringup/image_helpers.hpp"
#include "nvwa_br_bringup/script_util.hpp"
#include "nvwa_facts/calibration.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::bringup
{
namespace
{
constexpr double kMaxReprojectionPx = 2.0;

constexpr int kMinPoses = 3;
}  // namespace

namespace
{
class ExtrinsicsCollector : public rclcpp::Node
{
public:
  ExtrinsicsCollector(
    const ExtrinsicsOptions & options, const cv::aruco::Dictionary & dictionary)
  : rclcpp::Node("calib_extrinsics"), options_(options),
    detector_(dictionary, cv::aruco::DetectorParameters()),
    object_corners_(marker_object_corners(options.tag_size))
  {
    const auto info_qos = rclcpp::SensorDataQoS();
    info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      options_.camera_info_topic, info_qos,
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr message) { on_info(*message); });
  }

  void start_images()
  {
    image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      options_.rgb_topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Image::SharedPtr message) { on_frame(*message); });
  }

  bool has_intrinsics() const { return has_intrinsics_; }
  const std::vector<nvwa::facts::Pose3> & poses() const { return poses_; }
  const std::vector<double> & reprojections() const { return reprojections_; }

private:
  void on_info(const sensor_msgs::msg::CameraInfo & message)
  {
    // camera_info 每帧都可能重复发，避免反复构造 Mat。
    if (has_intrinsics_) {
      return;
    }
    cv::Mat camera_matrix(3, 3, CV_64F);
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        camera_matrix.at<double>(row, column) = message.k[static_cast<std::size_t>(row * 3 + column)];
      }
    }
    if (camera_matrix.at<double>(0, 0) <= 0.0) {
      return;
    }
    camera_matrix_ = camera_matrix;
    // 畸变系数缺失时给零：D435i 的 image_rect 已经去过畸变，
    // 但驱动通常仍然会报一组（近似为零的）D，两者都不影响 PnP 的可用性。
    if (message.d.empty()) {
      distortion_ = cv::Mat::zeros(5, 1, CV_64F);
    } else {
      distortion_ = cv::Mat(static_cast<int>(message.d.size()), 1, CV_64F);
      for (std::size_t index = 0; index < message.d.size(); ++index) {
        distortion_.at<double>(static_cast<int>(index), 0) = message.d[index];
      }
    }
    has_intrinsics_ = true;
  }

  void on_frame(const sensor_msgs::msg::Image & message)
  {
    if (!has_intrinsics_) {
      return;
    }
    cv::Mat mono;
    std::string conversion_error;
    if (!to_mono8(message, mono, conversion_error)) {
      if (!error_reported_) {
        error_reported_ = true;
        RCLCPP_WARN(get_logger(), "%s", conversion_error.c_str());
      }
      return;
    }

    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> rejected;
    detector_.detectMarkers(mono, corners, ids, rejected);
    if (ids.empty()) {
      return;
    }
    std::size_t index = 0;
    bool found = false;
    for (std::size_t position = 0; position < ids.size(); ++position) {
      if (ids[position] == options_.tag_id) {
        index = position;
        found = true;
        break;
      }
    }
    if (!found) {
      return;
    }

    std::vector<cv::Point2f> image_points = corners[index];
    cv::Vec3d rotation_vector;
    cv::Vec3d translation_vector;
    const bool solved = cv::solvePnP(
      object_corners_, image_points, camera_matrix_, distortion_, rotation_vector,
      translation_vector, false, cv::SOLVEPNP_IPPE_SQUARE);
    if (!solved) {
      return;
    }

    // 重投影自检：投影回图像平面，与实测角点比。这是唯一能在**单帧**层面
    // 判断"这一帧解岔了"的指标（多帧一致性只看得到帧间差异，看不到共同偏移）。
    std::vector<cv::Point2f> projected;
    cv::projectPoints(
      object_corners_, rotation_vector, translation_vector, camera_matrix_, distortion_,
      projected);
    double error_sum = 0.0;
    for (std::size_t point = 0; point < projected.size() && point < image_points.size(); ++point) {
      error_sum += std::hypot(
        static_cast<double>(projected[point].x - image_points[point].x),
        static_cast<double>(projected[point].y - image_points[point].y));
    }
    const double error = error_sum / static_cast<double>(std::max<std::size_t>(1, projected.size()));
    if (error > kMaxReprojectionPx) {
      std::cout << "  跳过一帧：重投影 " << fixed(error, 2) << " px > " <<
        fixed(kMaxReprojectionPx, 1) << "（板模糊或角度太斜）\n";
      std::cout.flush();
      return;
    }

    poses_.push_back(nvwa::facts::calibration::board_pose_from_rvec_tvec(
      {rotation_vector[0], rotation_vector[1], rotation_vector[2]},
      nvwa::facts::Vec3(translation_vector[0], translation_vector[1],
      translation_vector[2])));
    reprojections_.push_back(error);
  }

  ExtrinsicsOptions options_;
  cv::aruco::ArucoDetector detector_;
  std::vector<cv::Point3f> object_corners_;

  cv::Mat camera_matrix_;
  cv::Mat distortion_;
  bool has_intrinsics_ = false;
  bool error_reported_ = false;

  std::vector<nvwa::facts::Pose3> poses_;
  std::vector<double> reprojections_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
};
}  // namespace

int run_extrinsics_calibration(const ExtrinsicsOptions & options)
{
  const std::optional<cv::aruco::PredefinedDictionaryType> dictionary_type =
    aruco_dictionary_from_name(options.dictionary);
  if (!dictionary_type.has_value()) {
    std::cerr << "[FAIL] 未知的 ArUco 字典：" << options.dictionary << "\n  可用：";
    const std::vector<std::string> names = aruco_dictionary_names();
    for (std::size_t index = 0; index < names.size(); ++index) {
      std::cerr << (index == 0 ? "" : " / ") << names[index];
    }
    std::cerr << "\n";
    return 2;
  }
  if (options.tag_size <= 0.0) {
    std::cerr << "[FAIL] --tag-size 需要正数（米，量黑框外沿）\n";
    return 2;
  }
  if (!stdin_is_tty()) {
    banner("头部相机外参标定", {"[FAIL]  stdin 不是终端：单键采集不可用。"});
    std::cout << "请在真实终端里运行本工具（按键靠 stdin，经管道/launch 转发时收不到）。\n";
    return 1;
  }

  const cv::aruco::Dictionary dictionary =
    cv::aruco::getPredefinedDictionary(*dictionary_type);
  auto node = std::make_shared<ExtrinsicsCollector>(options, dictionary);

  const nvwa::facts::Pose3 board_in_base(
    nvwa::facts::Vec3(options.tag_x, options.tag_y, 0.0), 0.0, 0.0, options.tag_yaw,
    "base_link");

  banner("头部相机外参标定", {
    "板：" + options.dictionary + " id=" + std::to_string(options.tag_id) + " 边长 " +
      fixed(options.tag_size * 1000.0, 0) + " mm（平放地面）",
    "声明的板位姿（base_link）：x=" + signed_fixed(options.tag_x, 3) + " y=" +
      signed_fixed(options.tag_y, 3) + " yaw=" + signed_fixed(options.tag_yaw, 3) + " rad，z=0",
    "[WARN] 这个位姿是**你声明的**，不是测出来的：请用水平仪放平、卷尺量准。",
    "按 s 采集（需检测到板），按 q 结束；建议 " + std::to_string(options.samples) +
      "+ 帧，且变换机器人与板的相对位置",
  });

  node->start_images();
  NodeSpinner spinner(node);
  Keypress keys;

  std::size_t reported = 0;
  while (rclcpp::ok()) {
    if (!spinner.spin_once(std::chrono::milliseconds(50))) {
      break;
    }
    // 只要采到新帧就反馈一次（无论是否按键）——现场最怕"按了 s 却不知道有没有采进"。
    if (node->poses().size() > reported) {
      reported = node->poses().size();
      std::cout << "  已采集 " << reported << " 帧（重投影 " <<
        fixed(node->reprojections().back(), 2) << " px）\n";
      std::cout.flush();
    }
    const KeyCommand command = key_command(keys.poll());
    if (command == KeyCommand::QUIT) {
      break;
    }
    if (command == KeyCommand::CAPTURE && node->poses().size() == reported) {
      // 按了 s 但本帧没新增：说明这一帧没检测到板或误差过大。
      std::cout << "  这一帧没采到：把板放近/正对一点，避免强反光与视角过斜\n";
      std::cout.flush();
    }
  }

  const std::size_t pose_count = node->poses().size();
  if (pose_count < static_cast<std::size_t>(kMinPoses)) {
    std::cout << "[FAIL] 样本不足（" << pose_count << " 帧 < " << kMinPoses
              << "），无法解算\n";
    return 1;
  }
  if (!node->has_intrinsics()) {
    std::cout << "[FAIL] 没有收到 camera_info（话题 " << options.camera_info_topic
              << "）：外参解算必须有内参\n";
    return 1;
  }

  const nvwa::facts::calibration::ExtrinsicsResult result =
    nvwa::facts::calibration::solve_camera_to_base(node->poses(), board_in_base);
  const nvwa::facts::calibration::Dispersion reproduction =
    nvwa::facts::calibration::summarize_dispersion(node->reprojections());

  banner("标定结果", {
    "平移 (x, y, z) = (" + signed_fixed(result.translation.x, 4) + ", " +
      signed_fixed(result.translation.y, 4) + ", " + signed_fixed(result.translation.z, 4) +
      ") m",
    "旋转 (r, p, y) = (" + signed_fixed(result.roll, 5) + ", " + signed_fixed(result.pitch, 5) +
      ", " + signed_fixed(result.yaw, 5) + ") rad",
    "样本 " + std::to_string(result.n_samples) + " 帧；平移重复性 RMS " +
      fixed(result.rms_m * 1000.0, 2) + " mm；旋转离散 " +
      fixed(result.rotation_spread_deg, 3) + "°",
    "单帧 PnP 重投影 均值 " + fixed(reproduction.mean, 2) + " px（最大 " +
      fixed(reproduction.max, 2) + " px）",
  });
  std::cout << "判据：平移重复性 ≤5 mm、旋转离散 ≤1.0°、样本 ≥5 帧\n";
  std::cout << verdict(
    result.ok(), "重复性与样本量达标，可以写回 extrinsics.head_camera_to_base",
    "重复性差 -> 内参错 / 板被碰 / 某帧 PnP 解岔；请换位姿重采，不要靠调阈值蒙过去") << "\n";
  std::cout << "\n" << result.height_check(options.expected_height) << "\n";
  yaml_fragment_output(result.to_yaml_fragment(), options.save, "calib_extrinsics");
  std::cout << "\n下一步：改完 vision.yaml 后重跑\n";
  std::cout << "    ros2 run nvwa_devtools meic_vision_cli --selftest\n";
  std::cout << "    ros2 run nvwa_devtools meic_vision_demo   # 看视角规划器给出的 gamma 是否合理\n";
  return 0;
}
}  // namespace nvwa::bringup

// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  using namespace nvwa::bringup;

  ArgParser parser(
    "ros2 run nvwa_br_bringup calib_extrinsics",
    "头部相机外参标定（相机 -> base_link）：地面平放 ArUco 板，多帧解算并报告重复性。");
  parser.add_option("rgb-topic", "彩色图话题", "/nuwa/camera_head/rgb");
  parser.add_option(
    "camera-info-topic", "camera_info 话题（提供内参）", "/nuwa/camera_head/camera_info");
  parser.add_option("dict", "ArUco 字典名，如 DICT_4X4_50 / DICT_5X5_100", "DICT_4X4_50");
  parser.add_option("tag-id", "板的 marker id", "0");
  parser.add_option("tag-size", "marker 边长（米，量黑框外沿）", "0.08");
  parser.add_option("samples", "建议最少采多少帧", "20");
  parser.add_option("tag-x", "板中心在 base_link 下的 x（米）", "0.0");
  parser.add_option("tag-y", "板中心在 base_link 下的 y（米）", "0.0");
  parser.add_option("tag-yaw", "板绕 z 的朝向（弧度）", "0.0");
  parser.add_option("expected-height", "卷尺量到的相机光心高度（米），用于对账");
  parser.add_option("save", "bringup 的 config 目录（写 *.suggest.yaml）");

  std::string error;
  const ArgParser::Result parsed = parser.parse(argc, argv, error);
  if (parsed == ArgParser::Result::HELP) {
    std::cout << parser.help_text();
    std::cout << "\n可用字典：";
    const std::vector<std::string> names = aruco_dictionary_names();
    for (std::size_t index = 0; index < names.size(); ++index) {
      std::cout << (index == 0 ? "" : " / ") << names[index];
    }
    std::cout << "\n";
    return 0;
  }
  if (parsed == ArgParser::Result::ERROR) {
    std::cerr << "[FAIL] " << error << "\n";
    return 2;
  }

  ExtrinsicsOptions options;
  options.rgb_topic = parser.get("rgb-topic");
  options.camera_info_topic = parser.get("camera-info-topic");
  options.dictionary = parser.get("dict");
  if (!to_int(parser.get("tag-id"), options.tag_id) || options.tag_id < 0) {
    std::cerr << "[FAIL] --tag-id 需要 >= 0 的整数\n";
    return 2;
  }
  if (!to_double(parser.get("tag-size"), options.tag_size)) {
    std::cerr << "[FAIL] --tag-size 需要数字（米）\n";
    return 2;
  }
  if (!to_int(parser.get("samples"), options.samples) || options.samples < 3) {
    std::cerr << "[FAIL] --samples 需要 >= 3 的整数\n";
    return 2;
  }
  if (!to_double(parser.get("tag-x"), options.tag_x) ||
    !to_double(parser.get("tag-y"), options.tag_y) ||
    !to_double(parser.get("tag-yaw"), options.tag_yaw))
  {
    std::cerr << "[FAIL] --tag-x / --tag-y / --tag-yaw 需要数字\n";
    return 2;
  }
  if (!parser.get("expected-height").empty()) {
    double expected = 0.0;
    if (!to_double(parser.get("expected-height"), expected) || expected <= 0.0) {
      std::cerr << "[FAIL] --expected-height 需要正数（米）\n";
      return 2;
    }
    options.expected_height = expected;
  }
  if (!parser.get("save").empty()) {
    options.save = std::filesystem::path(parser.get("save"));
  }

  return run_with_lifecycle(
    argc, argv, [&options]() { return run_extrinsics_calibration(options); });
}

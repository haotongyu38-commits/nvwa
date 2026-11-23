#include "nvwa_br_bringup/calib_intrinsics.hpp"

#include <algorithm>
#include <iostream>
#include <limits>
#include <memory>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "nvwa_br_bringup/args.hpp"
#include "nvwa_br_bringup/dataset_layout.hpp"
#include "nvwa_br_bringup/image_helpers.hpp"
#include "nvwa_br_bringup/script_util.hpp"
#include "nvwa_facts/calibration.hpp"

namespace nvwa::bringup
{
namespace
{
class IntrinsicsCollector : public rclcpp::Node
{
public:
  explicit IntrinsicsCollector(const IntrinsicsOptions & options)
  : rclcpp::Node("calib_intrinsics"), options_(options)
  {
    object_points_ = chessboard_object_points(options_.columns, options_.rows,
        options_.square_size);
    const auto image_qos = rclcpp::SensorDataQoS();
    image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      options_.rgb_topic, image_qos,
      [this](const sensor_msgs::msg::Image::SharedPtr message) { on_image(*message); });
    info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      options_.camera_info_topic, image_qos,
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr message) { on_info(*message); });
    RCLCPP_INFO(
      get_logger(), "等待图像：%s（棋盘 %d×%d 内角点）", options_.rgb_topic.c_str(),
      options_.columns, options_.rows);
  }

  bool capture()
  {
    if (!has_detection_) {
      return false;
    }
    samples_.push_back(last_corners_);
    return true;
  }

  bool report_ready() const { return reported_.valid && has_image_size_; }

  const dataset::CameraInfoSnapshot & reported() const { return reported_; }
  const std::vector<std::vector<cv::Point2f>> & samples() const { return samples_; }
  const std::vector<cv::Point3f> & object_points() const { return object_points_; }
  bool has_image_size() const { return has_image_size_; }
  cv::Size image_size() const { return image_size_; }

private:
  void on_info(const sensor_msgs::msg::CameraInfo & message)
  {
    reported_.valid = true;
    reported_.width = static_cast<int>(message.width);
    reported_.height = static_cast<int>(message.height);
    reported_.k.assign(message.k.begin(), message.k.end());
    reported_.d.assign(message.d.begin(), message.d.end());
    reported_.distortion_model = message.distortion_model;
    reported_.frame_id = message.header.frame_id;
  }

  void on_image(const sensor_msgs::msg::Image & message)
  {
    cv::Mat mono;
    std::string error;
    if (!to_mono8(message, mono, error)) {
      // 只在第一次报错：相机启动瞬间的空消息会刷屏，把真正的日志冲掉。
      if (!error_reported_) {
        error_reported_ = true;
        RCLCPP_WARN(get_logger(), "%s", error.c_str());
      }
      return;
    }
    image_size_ = mono.size();
    has_image_size_ = true;
    // 用 SB（Sector Based）版本：对模糊、畸变的容忍度明显好于经典
    // findChessboardCorners，且不需要再做 cornerSubPix 亚像素细化。
    std::vector<cv::Point2f> corners;
    const bool found = cv::findChessboardCornersSB(
      mono, cv::Size(options_.columns, options_.rows), corners);
    has_detection_ = found;
    if (found) {
      last_corners_ = std::move(corners);
    }
  }

  IntrinsicsOptions options_;
  std::vector<cv::Point3f> object_points_;

  std::vector<std::vector<cv::Point2f>> samples_;
  std::vector<cv::Point2f> last_corners_;
  bool has_detection_ = false;

  cv::Size image_size_{};
  bool has_image_size_ = false;
  bool error_reported_ = false;

  dataset::CameraInfoSnapshot reported_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
};

double reported_value(const dataset::CameraInfoSnapshot & snapshot, std::size_t index)
{
  return index < snapshot.k.size() ? snapshot.k[index] : 0.0;
}

int report_reported_only(
  const IntrinsicsCollector & node, const IntrinsicsOptions & options)
{
  const dataset::CameraInfoSnapshot & reported = node.reported();
  const double fx = reported_value(reported, 0);
  const double fy = reported_value(reported, 4);
  const double cx = reported_value(reported, 2);
  const double cy = reported_value(reported, 5);
  const int width = reported.width;
  const int height = reported.height;

  std::vector<std::string> lines;
  lines.push_back(
    "fx=" + fixed(fx, 2) + "  fy=" + fixed(fy, 2) + "  cx=" + fixed(cx, 2) + "  cy=" +
    fixed(cy, 2));
  lines.push_back("分辨率 " + std::to_string(width) + "×" + std::to_string(height));
  if (node.has_image_size()) {
    lines.push_back(
      "图像实际 " + std::to_string(node.image_size().width) + "×" +
      std::to_string(node.image_size().height));
  } else {
    lines.push_back("图像实际 尚未收到（话题 " + options.rgb_topic + "）");
  }
  banner("camera_info 校验（未重新标定）", lines);

  bool resolution_mismatch = false;
  if (node.has_image_size() &&
    (width != node.image_size().width || height != node.image_size().height))
  {
    resolution_mismatch = true;
    std::cout << "[FAIL] camera_info 分辨率 " << width << "×" << height << " 与图像 "
              << node.image_size().width << "×" << node.image_size().height
              << " 不一致：这是『内参套错分辨率』的典型症状，先修驱动再谈标定\n";
  }

  const std::pair<bool, std::string> sane =
    nvwa::facts::calibration::check_intrinsics_sane(fx, fy, width, height);
  std::cout << verdict(sane.first, sane.second, sane.second) << "\n";
  if (!reported.valid) {
    std::cout << "[FAIL] 没有收到 camera_info（话题 " << options.camera_info_topic
              << "）：先确认驱动在发这个话题\n";
  }
  std::cout << "提示：运行时不使用本文件，节点每帧都用 camera_info 覆盖配置内参；"
               "这里只是提前发现分辨率/话题错配。\n";
  return (sane.first && !resolution_mismatch) ? 0 : 1;
}
}  // namespace

int run_intrinsics_calibration(const IntrinsicsOptions & options)
{
  auto node = std::make_shared<IntrinsicsCollector>(options);
  NodeSpinner spinner(node);

  if (options.verify_only) {
    // 校验模式：等到有 camera_info + 一帧图像即可。200 × 50 ms = 10 s 上限，
    // 与 Python 版一致 —— 相机没起时不该无限等下去。
    for (int attempt = 0; attempt < 200; ++attempt) {
      if (!spinner.spin_once(std::chrono::milliseconds(50))) {
        break;
      }
      if (node->report_ready()) {
        break;
      }
    }
    return report_reported_only(*node, options);
  }

  if (!stdin_is_tty()) {
    // 交互模式依赖单键输入：没有终端时按键永远收不到，Python 版会在这里
    // 无限空转（现场表现为"卡死"）。这里直接给出可执行的替代命令。
    banner("内参标定", {"[FAIL]  stdin 不是终端：单键采集不可用。"});
    std::cout << "请在真实终端里运行本工具，或改用只校验模式：\n";
    std::cout << "    ros2 run nvwa_br_bringup calib_intrinsics --verify-only\n";
    return 1;
  }

  banner("内参标定", {
    "棋盘 " + std::to_string(options.columns) + "×" + std::to_string(options.rows) +
      " 内角点，方格 " + fixed(options.square_size * 1000.0, 1) + " mm",
    "至少需要 " + std::to_string(options.min_views) + " 帧；覆盖：远/近 × 左/中/右 × 上/下 倾斜",
    "按 s 采集当前帧（需检测到角点），按 q 结束计算",
  });

  Keypress keys;
  bool hinted = false;
  while (rclcpp::ok()) {
    if (!spinner.spin_once(std::chrono::milliseconds(50))) {
      break;
    }
    const KeyCommand command = key_command(keys.poll());
    if (command == KeyCommand::QUIT) {
      break;
    }
    if (command == KeyCommand::CAPTURE) {
      if (node->capture()) {
        std::cout << "  已采集 " << node->samples().size() << " 帧\n";
      } else {
        std::cout << "  未检测到完整棋盘：把整块棋盘放进视野、避免反光与遮挡\n";
      }
      std::cout.flush();
    }
    if (!hinted && static_cast<int>(node->samples().size()) >= options.min_views) {
      hinted = true;
      std::cout << "  已达最少帧数，可继续采（推荐 15–20 帧）或按 q 结束\n";
      std::cout.flush();
    }
  }

  const std::size_t sample_count = node->samples().size();
  if (sample_count < 4) {
    std::cout << "[FAIL] 样本不足（" << sample_count << " 帧 < 4），无法标定\n";
    return 1;
  }
  if (!node->has_image_size()) {
    std::cout << "[FAIL] 没有收到任何图像（话题 " << options.rgb_topic << "）\n";
    return 1;
  }

  const cv::Size size = node->image_size();
  std::vector<std::vector<cv::Point3f>> object_sets(sample_count, node->object_points());
  std::vector<std::vector<cv::Point2f>> image_sets = node->samples();

  // 用 camera_info 报的内参当初值：焦距收敛更快，也更不容易跑到荒谬解
  // （比如 fx 与 fy 差十倍那种"数学上收敛、物理上不可能"的解）。
  cv::Mat camera_matrix = cv::Mat::eye(3, 3, CV_64F);
  const dataset::CameraInfoSnapshot & reported = node->reported();
  const double initial_fx = reported.valid ? reported_value(reported, 0) : size.width;
  const double initial_fy = reported.valid ? reported_value(reported, 4) : size.height;
  const double initial_cx = reported.valid ? reported_value(reported, 2) : size.width / 2.0;
  const double initial_cy = reported.valid ? reported_value(reported, 5) : size.height / 2.0;
  camera_matrix.at<double>(0, 0) = initial_fx > 0.0 ? initial_fx : size.width;
  camera_matrix.at<double>(1, 1) = initial_fy > 0.0 ? initial_fy : size.height;
  camera_matrix.at<double>(0, 2) = initial_cx > 0.0 ? initial_cx : size.width / 2.0;
  camera_matrix.at<double>(1, 2) = initial_cy > 0.0 ? initial_cy : size.height / 2.0;

  cv::Mat distortion = cv::Mat::zeros(5, 1, CV_64F);
  std::vector<cv::Mat> rotation_vectors;
  std::vector<cv::Mat> translation_vectors;
  double rms = 0.0;
  try {
    rms = cv::calibrateCamera(
      object_sets, image_sets, size, camera_matrix, distortion, rotation_vectors,
      translation_vectors);
  } catch (const cv::Exception & error) {
    // 角点顺序/数量对不上时 calibrateCamera 抛异常；给出人话而不是 OpenCV 的栈。
    std::cout << "[FAIL] 标定失败：" << error.what() << "\n";
    std::cout << "  常见原因：棋盘内角点数填错（--pattern 是内角点数，不是方格数）、"
                 "角点被遮挡、或采到的帧几乎都是同一个视角\n";
    return 1;
  }

  nvwa::facts::calibration::IntrinsicsResult result;
  result.fx = camera_matrix.at<double>(0, 0);
  result.fy = camera_matrix.at<double>(1, 1);
  result.cx = camera_matrix.at<double>(0, 2);
  result.cy = camera_matrix.at<double>(1, 2);
  result.width = size.width;
  result.height = size.height;
  result.dist.clear();
  result.dist.reserve(distortion.total());
  for (int index = 0; index < static_cast<int>(distortion.total()); ++index) {
    result.dist.push_back(distortion.at<double>(index));
  }
  result.rms_px = rms;
  result.n_views = static_cast<int>(sample_count);

  banner("标定结果", {
    "fx=" + fixed(result.fx, 2) + "  fy=" + fixed(result.fy, 2) + "  cx=" +
      fixed(result.cx, 2) + "  cy=" + fixed(result.cy, 2),
    "分辨率 " + std::to_string(result.width) + "×" + std::to_string(result.height) + "，" +
      std::to_string(result.n_views) + " 帧，重投影 RMS " + fixed(result.rms_px, 3) + " px",
    "等效焦距（几何平均）" +
      fixed(nvwa::facts::calibration::diagonal_of_intrinsics(result.fx, result.fy), 1) +
      " px",
  });
  std::cout << verdict(
    result.ok(), "RMS ≤0.5 px 且帧数 ≥8，可用于生产",
    "RMS 或帧数不达标：检查棋盘是否平整、图像是否模糊、视角是否过于单一") << "\n";
  const std::pair<bool, std::string> sane =
    nvwa::facts::calibration::check_intrinsics_sane(
    result.fx, result.fy, result.width, result.height);
  std::cout << verdict(sane.first, sane.second, sane.second) << "\n";
  if (reported.valid && reported_value(reported, 0) > 0.0) {
    std::cout << result.compare_with_reported(
      reported_value(reported, 0), reported_value(reported, 2), reported_value(reported, 5))
              << "\n";
  }
  yaml_fragment_output(result.to_yaml_fragment(), options.save, "calib_intrinsics");
  return 0;
}
}  // namespace nvwa::bringup

// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  using namespace nvwa::bringup;

  ArgParser parser(
    "ros2 run nvwa_br_bringup calib_intrinsics",
    "相机内参标定 / 校验（棋盘格）。--verify-only 只把 camera_info 与物理合理性查一遍。");
  parser.add_option("rgb-topic", "彩色图话题", "/nuwa/camera_head/rgb");
  parser.add_option(
    "camera-info-topic", "camera_info 话题（用于与出厂值对拍）",
    "/nuwa/camera_head/camera_info");
  parser.add_option("pattern", "内角点数，形如 8x5（**不是**方格数，要减 1）", "8x5");
  parser.add_option("square-size", "方格边长（米）", "0.025");
  parser.add_option("min-views", "最少采集多少帧才计算", "10");
  parser.add_flag("verify-only", "不采集，只把 camera_info 与物理合理性检查一遍");
  parser.add_option("save", "给出 bringup 的 config 目录时，会写 *.suggest.yaml 供人工合并");

  std::string error;
  const ArgParser::Result parsed = parser.parse(argc, argv, error);
  if (parsed == ArgParser::Result::HELP) {
    std::cout << parser.help_text();
    return 0;
  }
  if (parsed == ArgParser::Result::ERROR) {
    std::cerr << "[FAIL] " << error << "\n";
    return 2;
  }

  IntrinsicsOptions options;
  options.rgb_topic = parser.get("rgb-topic");
  options.camera_info_topic = parser.get("camera-info-topic");
  options.verify_only = parser.flag("verify-only");
  const std::optional<std::pair<int, int>> pattern = parse_pattern(parser.get("pattern"));
  if (!pattern.has_value()) {
    std::cerr << "[FAIL] --pattern 需要形如 8x5 的**内角点**数量（不是方格数）\n";
    return 2;
  }
  options.columns = pattern->first;
  options.rows = pattern->second;
  if (!to_double(parser.get("square-size"), options.square_size) ||
    options.square_size <= 0.0)
  {
    std::cerr << "[FAIL] --square-size 需要正数（米，例如 0.025）\n";
    return 2;
  }
  if (!to_int(parser.get("min-views"), options.min_views) || options.min_views < 4) {
    std::cerr << "[FAIL] --min-views 需要 >= 4 的整数（少于 4 帧解不出内参）\n";
    return 2;
  }
  if (!parser.get("save").empty()) {
    options.save = std::filesystem::path(parser.get("save"));
  }

  return run_with_lifecycle(
    argc, argv, [&options]() { return run_intrinsics_calibration(options); });
}

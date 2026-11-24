#include "nvwa_br_bringup/collect_dataset.hpp"

#include <csignal>
#include <fcntl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "nvwa_br_bringup/args.hpp"
#include "nvwa_br_bringup/dataset_layout.hpp"
#include "nvwa_br_bringup/image_helpers.hpp"
#include "nvwa_br_bringup/script_util.hpp"

namespace nvwa::bringup
{
namespace
{
class BagRecorder
{
public:
  ~BagRecorder() { stop(); }

  bool start(const std::vector<std::string> & arguments, std::string & error)
  {
    error.clear();
    if (pid_ > 0) {
      return true;
    }
    std::vector<char *> argv;
    argv.reserve(arguments.size() + 1);
    for (const std::string & argument : arguments) {
      argv.push_back(const_cast<char *>(argument.c_str()));
    }
    argv.push_back(nullptr);
    const pid_t pid = ::fork();
    if (pid < 0) {
      error = std::string("无法 fork 出 ros2 bag record：") + std::strerror(errno);
      return false;
    }
    if (pid == 0) {
      // 子进程：新会话（脱离我们的进程组），这样 Ctrl-C 只由本工具处理一次，
      // 不会出现"bag 和采集工具同时收到 SIGINT"的时序问题。
      ::setsid();
      ::execvp(argv[0], argv.data());
      std::fprintf(stderr, "exec ros2 bag record 失败：%s\n", std::strerror(errno));
      ::_exit(127);
    }
    pid_ = pid;
    return true;
  }

  void stop()
  {
    if (pid_ <= 0) {
      return;
    }
    const pid_t pid = pid_;
    pid_ = -1;
    ::kill(pid, SIGTERM);
    int status = 0;
    for (int attempt = 0; attempt < 100; ++attempt) {
      const pid_t done = ::waitpid(pid, &status, WNOHANG);
      if (done == pid || done < 0) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    ::kill(pid, SIGKILL);
    ::waitpid(pid, &status, 0);
  }

  bool running() const { return pid_ > 0; }

private:
  pid_t pid_ = -1;
};

std::string read_first_line(const std::vector<std::string> & arguments)
{
  if (arguments.empty()) {
    return {};
  }
  std::string line;
  int output_pipe[2];
  if (::pipe(output_pipe) != 0) {
    return {};
  }
  const pid_t pid = ::fork();
  if (pid < 0) {
    ::close(output_pipe[0]);
    ::close(output_pipe[1]);
    return {};
  }
  if (pid == 0) {
    ::close(output_pipe[0]);
    if (::dup2(output_pipe[1], STDOUT_FILENO) < 0) {
      ::_exit(127);
    }
    ::close(output_pipe[1]);
    const int null_fd = ::open("/dev/null", O_WRONLY);
    if (null_fd >= 0) {
      ::dup2(null_fd, STDERR_FILENO);
      ::close(null_fd);
    }
    std::vector<char *> argv;
    argv.reserve(arguments.size() + 1);
    for (const std::string & argument : arguments) {
      argv.push_back(const_cast<char *>(argument.c_str()));
    }
    argv.push_back(nullptr);
    ::execvp(argv[0], argv.data());
    ::_exit(127);
  }

  ::close(output_pipe[1]);
  char buffer[256];
  ssize_t read_count = 0;
  while ((read_count = ::read(output_pipe[0], buffer, sizeof(buffer))) > 0) {
    for (ssize_t index = 0; index < read_count; ++index) {
      const char character = buffer[index];
      if ((character == '\n' || character == '\r') || line.size() >= 255U) {
        continue;
      }
      line.push_back(character);
    }
  }
  ::close(output_pipe[0]);
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
  }
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    return {};
  }
  return line;
}

double median_of(std::vector<double> values)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2;
  if (values.size() % 2 == 1) {
    return values[middle];
  }
  return (values[middle - 1] + values[middle]) / 2.0;
}

std::uintmax_t directory_size_bytes(const std::filesystem::path & root)
{
  std::uintmax_t total = 0;
  std::error_code code;
  if (!std::filesystem::exists(root, code)) {
    return 0;
  }
  for (const auto & entry : std::filesystem::recursive_directory_iterator(
      root, std::filesystem::directory_options::skip_permission_denied, code))
  {
    if (code) {
      break;
    }
    if (entry.is_regular_file(code) && !code) {
      total += entry.file_size(code);
      code.clear();
    }
  }
  return total;
}

class DatasetRecorder : public rclcpp::Node
{
public:
  explicit DatasetRecorder(const DatasetOptions & options, std::filesystem::path frames_dir)
  : rclcpp::Node("collect_dataset"), options_(options), frames_dir_(std::move(frames_dir))
  {
  }

  void initialize()
  {
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    // spin_thread=false：/tf 的订阅挂在**本节点**上，由主循环的 executor 一起 spin。
    // 另起线程会让采集节奏与 TF 回调抢锁，而且退出时多一个线程要收。
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    const auto image_qos = rclcpp::SensorDataQoS();
    rgb_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      options_.rgb_topic, image_qos,
      [this](const sensor_msgs::msg::Image::SharedPtr message) { on_rgb(*message); });
    depth_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      options_.depth_topic, image_qos,
      [this](const sensor_msgs::msg::Image::SharedPtr message) { on_depth(*message); });
    info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      options_.info_topic, image_qos,
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr message) { on_info(*message); });
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      options_.odom_topic, rclcpp::QoS(20),
      [this](const nav_msgs::msg::Odometry::SharedPtr message) { on_odom(*message); });
  }

  bool ready() const { return has_rgb_ && has_depth_ && info_.valid; }
  int frames() const { return frames_; }
  int skipped_sync() const { return skipped_sync_; }
  const std::vector<double> & deltas() const { return deltas_; }
  const dataset::CameraInfoSnapshot & info() const { return info_; }

  std::pair<bool, std::string> capture(int index, const std::string & label)
  {
    if (!ready()) {
      return {false, "等待 RGB/深度/camera_info"};
    }
    const double delta = std::abs(rgb_stamp_ - depth_stamp_);
    if (delta > options_.sync_s) {
      ++skipped_sync_;
      return {false, "跳过：RGB/深度时间差 " + fixed(delta * 1000.0, 0) + " ms > " +
        fixed(options_.sync_s * 1000.0, 0) + " ms"};
    }
    if (rgb_.size() != depth_.size()) {
      // 分辨率不一致说明驱动没做 align_depth。这不是"能凑合"的问题：深度像素与
      // 彩色像素不再一一对应，任何 2D/3D 关联都无意义。
      return {false, "跳过：RGB " + std::to_string(rgb_.cols) + "×" +
        std::to_string(rgb_.rows) + " 与深度 " + std::to_string(depth_.cols) + "×" +
        std::to_string(depth_.rows) + " 分辨率不一致（未做 align_depth？）"};
    }

    const std::filesystem::path frame_dir = frames_dir_ / dataset::frame_dir_name(index);
    std::string error;
    if (!ensure_parent_dir(frame_dir / "rgb.png", error)) {
      return {false, "无法创建帧目录：" + error};
    }
    // imwrite 失败必须显式报出来：只读挂载、磁盘满时它会返回 false 而不抛异常，
    // 结果是"采了 60 帧，目录里一张图都没有"。
    if (!cv::imwrite((frame_dir / "rgb.png").string(), rgb_)) {
      return {false, "写 rgb.png 失败（磁盘满或目录只读？）：" + frame_dir.string()};
    }
    if (!write_npy_f32(frame_dir / "depth.npy", depth_, error)) {
      return {false, error};
    }

    // camera_info 快照 + 当帧时间戳：回放时"这一帧用的内参"必须自证，
    // 否则换了分辨率之后没人能判断旧数据集是按哪组内参反投影的。
    YAML::Node camera_info = dataset::camera_info_yaml(info_);
    if (camera_info.IsMap()) {
      camera_info["stamp"] = rgb_stamp_;
    }
    if (!save_yaml(frame_dir / "camera_info.yaml", camera_info, error)) {
      return {false, error};
    }
    if (!save_yaml(frame_dir / "odom.yaml", dataset::odom_yaml(odom_), error)) {
      return {false, error};
    }

    // TF：把 base<-camera 的外参链一起存下来，回放时不必重放 TF 树。
    dataset::TransformSnapshot transform;
    const std::string key = options_.base_frame + "<-" + options_.camera_frame;
    try {
      const geometry_msgs::msg::TransformStamped stamped = tf_buffer_->lookupTransform(
        options_.base_frame, options_.camera_frame, tf2::TimePointZero);
      transform.valid = true;
      transform.translation = {{stamped.transform.translation.x, stamped.transform.translation.y,
        stamped.transform.translation.z}};
      transform.rotation = {{stamped.transform.rotation.x, stamped.transform.rotation.y,
        stamped.transform.rotation.z, stamped.transform.rotation.w}};
    } catch (const tf2::TransformException & exception) {
      // TF 缺失不中断采集，但必须留下原因。
      transform.valid = false;
      transform.error = exception.what();
    }
    if (!save_yaml(frame_dir / "tf.yaml", dataset::tf_yaml(key, transform), error)) {
      return {false, error};
    }

    dataset::FrameLabel frame_label;
    frame_label.label = label;
    frame_label.note = options_.note;
    frame_label.rgb_stamp = rgb_stamp_;
    frame_label.depth_stamp = depth_stamp_;
    frame_label.sync_delta_s = delta;
    frame_label.depth_encoding = depth_encoding_;
    frame_label.valid_depth_ratio =
      valid_depth_ratio(depth_, options_.min_depth, options_.max_depth);
    if (!save_yaml(frame_dir / "label.yaml", dataset::label_yaml(frame_label), error)) {
      return {false, error};
    }

    ++frames_;
    deltas_.push_back(delta);
    return {true, "#" + dataset::frame_dir_name(index) + "  Δt=" +
      fixed(delta * 1000.0, 0) + " ms  有效深度 " +
      fixed(frame_label.valid_depth_ratio * 100.0, 0) + "%"};
  }

private:
  void on_rgb(const sensor_msgs::msg::Image & message)
  {
    cv::Mat bgr;
    std::string error;
    if (!to_bgr8(message, bgr, error)) {
      if (!error_reported_) {
        error_reported_ = true;
        RCLCPP_WARN(get_logger(), "%s", error.c_str());
      }
      return;
    }
    rgb_ = std::move(bgr);
    rgb_stamp_ = stamp_to_seconds(message.header.stamp);
    has_rgb_ = true;
  }

  void on_depth(const sensor_msgs::msg::Image & message)
  {
    cv::Mat depth;
    std::string error;
    if (!to_depth_meters(message, depth, error)) {
      if (!depth_error_reported_) {
        depth_error_reported_ = true;
        RCLCPP_WARN(get_logger(), "%s", error.c_str());
      }
      return;
    }
    depth_ = std::move(depth);
    depth_stamp_ = stamp_to_seconds(message.header.stamp);
    depth_encoding_ = message.encoding;
    has_depth_ = true;
  }

  void on_info(const sensor_msgs::msg::CameraInfo & message)
  {
    info_.valid = true;
    info_.width = static_cast<int>(message.width);
    info_.height = static_cast<int>(message.height);
    info_.k.assign(message.k.begin(), message.k.end());
    info_.d.assign(message.d.begin(), message.d.end());
    info_.distortion_model = message.distortion_model;
    info_.frame_id = message.header.frame_id;
  }

  void on_odom(const nav_msgs::msg::Odometry & message)
  {
    odom_.valid = true;
    odom_.x = message.pose.pose.position.x;
    odom_.y = message.pose.pose.position.y;
    odom_.z = message.pose.pose.position.z;
    odom_.qx = message.pose.pose.orientation.x;
    odom_.qy = message.pose.pose.orientation.y;
    odom_.qz = message.pose.pose.orientation.z;
    odom_.qw = message.pose.pose.orientation.w;
    odom_.frame_id = message.header.frame_id;
    odom_.child_frame_id = message.child_frame_id;
    odom_.stamp = stamp_to_seconds(message.header.stamp);
  }

  DatasetOptions options_;
  std::filesystem::path frames_dir_;

  cv::Mat rgb_;
  cv::Mat depth_;
  double rgb_stamp_ = 0.0;
  double depth_stamp_ = 0.0;
  std::string depth_encoding_;
  bool has_rgb_ = false;
  bool has_depth_ = false;
  bool error_reported_ = false;
  bool depth_error_reported_ = false;

  dataset::CameraInfoSnapshot info_;
  dataset::OdomSnapshot odom_;

  int frames_ = 0;
  int skipped_sync_ = 0;
  std::vector<double> deltas_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
};

void write_meta(
  const std::filesystem::path & root, const DatasetRecorder & node,
  const DatasetOptions & options)
{
  dataset::MetaInputs inputs;
  inputs.created_at = now_iso8601_seconds();
  inputs.note = options.note;
  inputs.rgb_topic = options.rgb_topic;
  inputs.depth_topic = options.depth_topic;
  inputs.info_topic = options.info_topic;
  inputs.odom_topic = options.odom_topic;
  inputs.frames = node.frames();
  inputs.skipped_sync = node.skipped_sync();
  inputs.sync_tolerance_s = options.sync_s;
  inputs.camera_info = node.info();
  // 提交号：不在 git 仓库里也很正常（现场是拷贝过去的 install），那就写 null。
  const std::string commit = read_first_line({"git", "rev-parse", "--short", "HEAD"});
  if (!commit.empty()) {
    inputs.git_commit = commit;
  }
  std::string error;
  if (!save_yaml(root / "meta.yaml", dataset::meta_yaml(inputs), error)) {
    std::cout << "  [WARN] meta.yaml 写入失败：" << error << "\n";
  }

  // frames.csv：把目录清单固化成文本，便于 grep / 表格软件直接打开。
  std::vector<std::string> frame_dirs;
  std::error_code code;
  const std::filesystem::path frames_dir = root / "frames";
  if (std::filesystem::exists(frames_dir, code)) {
    for (const auto & entry : std::filesystem::directory_iterator(frames_dir, code)) {
      if (code) {
        break;
      }
      if (entry.is_directory(code) && !code) {
        frame_dirs.push_back(entry.path().filename().string());
      }
      code.clear();
    }
  }
  const std::string csv = dataset::frames_csv_text(frame_dirs, options.note);
  std::FILE * handle = std::fopen((root / "frames.csv").string().c_str(), "wb");
  if (handle == nullptr) {
    std::cout << "  [WARN] frames.csv 写入失败：" << (root / "frames.csv").string() << "\n";
    return;
  }
  std::fwrite(csv.data(), 1, csv.size(), handle);
  std::fclose(handle);
}

void print_summary(
  const std::filesystem::path & root, const DatasetRecorder & node)
{
  const double size_mb = static_cast<double>(directory_size_bytes(root)) / (1024.0 * 1024.0);
  banner("采集完成", {
    "保存 " + std::to_string(node.frames()) + " 帧，跳过（同步超限）" +
      std::to_string(node.skipped_sync()) + " 帧，占用 " + fixed(size_mb, 1) + " MB",
    "目录 " + root.string(),
    "meta.yaml 已写（含内参快照、坐标系约定、标签含义）",
  });
  if (!node.deltas().empty()) {
    const std::vector<double> & deltas = node.deltas();
    std::cout << "  RGB/深度时间差：中位 " << fixed(median_of(deltas) * 1000.0, 1)
              << " ms，最大 " << fixed(*std::max_element(deltas.begin(), deltas.end()) * 1000.0, 1)
              << " ms\n";
  }
  if (node.frames() == 0) {
    std::cout << "  [WARN] 一帧都没存下来：先确认话题名、相机是否在发数据、以及是否做了 align_depth\n";
  } else {
    std::cout << "  下一步：\n";
    std::cout << "    ros2 run nvwa_br_bringup calib_color --red <rgb.png> --blue <rgb.png> ...\n";
    std::cout << "    ros2 run nvwa_devtools meic_vision_profile   # 换成本数据集后看预算\n";
  }
}
}  // namespace

int run_dataset_collection(const DatasetOptions & options)
{
  const std::filesystem::path root = options.out.has_value()
    ? *options.out
    : std::filesystem::path(dataset::default_dataset_root_now());
  const std::filesystem::path frames_dir = root / "frames";
  std::string error;
  if (!ensure_parent_dir(frames_dir / ".keep", error)) {
    std::cout << "[FAIL] 无法创建输出目录 " << frames_dir.string() << "：" << error << "\n";
    return 1;
  }

  auto node = std::make_shared<DatasetRecorder>(options, frames_dir);
  node->initialize();
  NodeSpinner spinner(node);

  BagRecorder bag;
  if (options.rosbag) {
    const std::filesystem::path bag_dir = root / "rosbag";
    std::vector<std::string> arguments = {"ros2", "bag", "record", "-o", bag_dir.string()};
    for (const std::string & topic : {options.rgb_topic, options.depth_topic, options.info_topic,
        options.odom_topic, std::string("/tf"), std::string("/tf_static")})
    {
      arguments.push_back(topic);
    }
    std::string bag_error;
    if (bag.start(arguments, bag_error)) {
      std::cout << "  同时录制 rosbag -> " << bag_dir.string() << "（停止采集时一并结束）\n";
    } else {
      std::cout << "  [WARN] " << bag_error << "\n";
    }
  }

  banner("数据集采集", {
    "输出目录 " + root.string(),
    "RGB " + options.rgb_topic + " / 深度 " + options.depth_topic + " / 内参 " +
      options.info_topic,
    "同步阈值 " + fixed(options.sync_s * 1000.0, 0) + " ms；深度有效区间 [" +
      fixed(options.min_depth, 2) + ", " + fixed(options.max_depth, 2) + "] m",
    options.manual
    ? "手动模式：空格=存一帧，q=结束"
    : "自动模式：" + fixed(options.rate, 1) + " Hz，共 " + fixed(options.duration, 0) + " s",
    "提醒：锁曝光/锁白平衡；操作类场景要静止 ≥300 ms；覆盖多种光照与朝向",
  });

  if (options.manual && !stdin_is_tty()) {
    bag.stop();
    banner("数据集采集", {"[FAIL] stdin 不是终端：手动模式的按键不可用。"});
    std::cout << "请在真实终端里运行，或改用自动模式（--duration / --rate）。\n";
    return 1;
  }

  Keypress keys;
  int index = 0;
  const double started = monotonic_seconds();
  double next_at = started;

  while (rclcpp::ok()) {
    if (!spinner.spin_once(std::chrono::milliseconds(20))) {
      break;
    }
    const double now = monotonic_seconds();
    if (options.manual) {
      const KeyCommand command = key_command(keys.poll());
      if (command == KeyCommand::QUIT) {
        break;
      }
      if (command == KeyCommand::CAPTURE) {
        ++index;
        const std::pair<bool, std::string> outcome =
          node->capture(index, options.note.empty() ? "manual" : options.note);
        std::cout << "  " << (outcome.first ? "[OK] " : "[SKIP] ") << outcome.second << "\n";
        std::cout.flush();
        if (!outcome.first) {
          --index;  // 失败不占用编号：编号连续才能让 frames.csv 与目录一一对应
        }
      }
      continue;
    }
    if (now - started >= options.duration) {
      break;
    }
    if (now >= next_at) {
      // 采样节奏用单调时钟推进：系统时间被 NTP 拉一下不该导致"这一夜少采了一半"。
      next_at = now + 1.0 / std::max(options.rate, 0.1);
      ++index;
      const std::pair<bool, std::string> outcome = node->capture(index, options.note);
      if (outcome.first) {
        std::cout << "  [OK] " << outcome.second << "\n";
      } else {
        --index;
        // 同步超限的帧每秒都会出现一次，只报"跳过"会刷屏；这里保持逐条打印，
        // 因为它同时是"深度/RGB 是否真的对齐"的实时反馈。
        std::cout << "  [SKIP] " << outcome.second << "\n";
      }
      std::cout.flush();
    }
  }
  if (!rclcpp::ok()) {
    std::cout << "\n  收到停止信号，结束采集\n";
  }

  bag.stop();
  write_meta(root, *node, options);
  print_summary(root, *node);
  return node->frames() > 0 ? 0 : 1;
}
}  // namespace nvwa::bringup

// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  using namespace nvwa::bringup;

  ArgParser parser(
    "ros2 run nvwa_br_bringup collect_dataset",
    "采集 BR 视觉数据集（RGB + 深度 + 内参 + 里程计 + TF）。");
  parser.add_option("out", "输出目录；默认 dataset_<时间戳>");
  parser.add_option("rgb-topic", "彩色图话题", "/nuwa/camera_head/rgb");
  parser.add_option("depth-topic", "深度图话题", "/nuwa/camera_head/depth");
  parser.add_option("info-topic", "camera_info 话题", "/nuwa/camera_head/camera_info");
  parser.add_option("odom-topic", "里程计话题", "/nuwa/br/odometry");
  parser.add_option("base-frame", "底盘坐标系名", "base_link");
  parser.add_option("camera-frame", "头部相机坐标系名", "head_camera_link");
  parser.add_option("rate", "自动模式采样频率（Hz）", "2.0");
  parser.add_option("duration", "自动模式时长（秒）", "60.0");
  parser.add_flag("manual", "手动模式：空格存一帧，q 结束");
  parser.add_option("note", "本次采集的说明（写进 meta.yaml）");
  parser.add_option("sync-s", "RGB 与深度允许的最大时间差（秒）", "0.060");
  parser.add_option("min-depth", "深度有效下限（米）", "0.10");
  parser.add_option("max-depth", "深度有效上限（米）", "4.00");
  parser.add_flag("rosbag", "同时用 ros2 bag 录制一份原始数据");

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

  DatasetOptions options;
  if (!parser.get("out").empty()) {
    options.out = std::filesystem::path(parser.get("out"));
  }
  options.rgb_topic = parser.get("rgb-topic");
  options.depth_topic = parser.get("depth-topic");
  options.info_topic = parser.get("info-topic");
  options.odom_topic = parser.get("odom-topic");
  options.base_frame = parser.get("base-frame");
  options.camera_frame = parser.get("camera-frame");
  options.manual = parser.flag("manual");
  options.note = parser.get("note");
  options.rosbag = parser.flag("rosbag");
  if (!to_double(parser.get("rate"), options.rate) || options.rate <= 0.0) {
    std::cerr << "[FAIL] --rate 需要正数（Hz）\n";
    return 2;
  }
  if (!to_double(parser.get("duration"), options.duration) || options.duration <= 0.0) {
    std::cerr << "[FAIL] --duration 需要正数（秒）\n";
    return 2;
  }
  if (!to_double(parser.get("sync-s"), options.sync_s) || options.sync_s <= 0.0) {
    std::cerr << "[FAIL] --sync-s 需要正数（秒）\n";
    return 2;
  }
  if (!to_double(parser.get("min-depth"), options.min_depth) ||
    !to_double(parser.get("max-depth"), options.max_depth) ||
    options.min_depth < 0.0 || options.max_depth <= options.min_depth)
  {
    std::cerr << "[FAIL] 需要 0 <= --min-depth < --max-depth（米）\n";
    return 2;
  }

  return run_with_lifecycle(
    argc, argv, [&options]() { return run_dataset_collection(options); });
}

// 五个现场工具共用的薄工具层（对应 Python 版的 script_util.py）。
//
// 只做五件事，刻意保持很小：
// 1. 单键读取（采集/标定都是"按一下存一帧"，不能要求回车）；
// 2. Ctrl-C / SIGTERM 的干净退出（现场最常见的抱怨是"停一下打一屏 traceback"）；
// 3. 统一的打印格式（分节标题 + [OK]/[FAIL] 判据措辞）；
// 4. 把结果写成**可粘进 vision.yaml 的片段**（写旁挂 .suggest.yaml，不直接改配置）；
// 5. 键位与文本参数的解析（纯函数，可脱离 ROS 单测）。
//
// 为什么四份脚本共用一个实现：标定与采集在赛场上通常是"半夜改、跑一次、再改"，
// 四处各写一份按键/落盘逻辑，出错点会翻四倍。
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

namespace nvwa::bringup
{
// ---------------------------------------------------------------------------
// 终端能力探测
// ---------------------------------------------------------------------------
bool stdin_is_tty();
bool stdout_is_tty();

// ---------------------------------------------------------------------------
// 单键输入
// ---------------------------------------------------------------------------
class Keypress
{
public:
  Keypress();
  ~Keypress();
  Keypress(const Keypress &) = delete;
  Keypress & operator=(const Keypress &) = delete;

  bool is_tty() const { return is_tty_; }

  std::optional<char> poll();

  static void restore_terminal();

private:
  bool is_tty_ = false;
  bool owns_raw_mode_ = false;
};

// ---------------------------------------------------------------------------
// 按键语义
// ---------------------------------------------------------------------------
enum class KeyCommand : std::uint8_t {
  NONE,
  QUIT,
  CAPTURE,
  RED,
  BLUE,
  BACKGROUND,
  MIXED,
  UNKNOWN,
};

KeyCommand key_command(const std::optional<char> & key);

// ---------------------------------------------------------------------------
// 输出
// ---------------------------------------------------------------------------
void banner(const std::string & title, const std::vector<std::string> & lines = {});

std::string verdict(bool ok, const std::string & good, const std::string & bad);

std::string fixed(double value, int decimals);
std::string signed_fixed(double value, int decimals);

// ---------------------------------------------------------------------------
// 落盘
// ---------------------------------------------------------------------------
std::filesystem::path suggest_path(const std::filesystem::path & target);

bool save_yaml(const std::filesystem::path & path, const YAML::Node & data, std::string & error);

void yaml_fragment_output(
  const std::string & fragment, const std::optional<std::filesystem::path> & target,
  const std::string & section);

bool ensure_parent_dir(const std::filesystem::path & path, std::string & error);

// ---------------------------------------------------------------------------
// 时间
// ---------------------------------------------------------------------------
double stamp_to_seconds(std::int32_t sec, std::uint32_t nanosec);
double stamp_to_seconds(const builtin_interfaces::msg::Time & stamp);

double monotonic_seconds();

std::string now_iso8601_seconds();

// ---------------------------------------------------------------------------
// ROS 生命周期
// ---------------------------------------------------------------------------
int run_with_lifecycle(int argc, char ** argv, const std::function<int()> & body);

class NodeSpinner
{
public:
  explicit NodeSpinner(const rclcpp::Node::SharedPtr & node);

  bool spin_once(std::chrono::milliseconds timeout);

private:
  rclcpp::executors::SingleThreadedExecutor executor_;
};

// ---------------------------------------------------------------------------
// 文本参数解析
// ---------------------------------------------------------------------------
std::optional<std::pair<int, int>> parse_pattern(const std::string & text);

std::optional<std::array<int, 4>> parse_roi(const std::string & text);
std::optional<std::vector<int>> parse_int_list(const std::string & text, char separator);
}  // namespace nvwa::bringup

#include "nvwa_br_bringup/script_util.hpp"

#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <iostream>
#include <stdexcept>

#include <rclcpp/exceptions.hpp>

#include "nvwa_br_bringup/args.hpp"

namespace nvwa::bringup
{
namespace
{
struct TerminalState {
  bool saved = false;
  struct termios original {};
  int owners = 0;
};

TerminalState & terminal_state()
{
  static TerminalState state;
  return state;
}
}  // namespace

// ---------------------------------------------------------------------------
// 终端能力探测
// ---------------------------------------------------------------------------
bool stdin_is_tty()
{
  return ::isatty(STDIN_FILENO) == 1;
}

bool stdout_is_tty()
{
  return ::isatty(STDOUT_FILENO) == 1;
}

// ---------------------------------------------------------------------------
// 单键输入
// ---------------------------------------------------------------------------
Keypress::Keypress()
{
  is_tty_ = stdin_is_tty();
  if (!is_tty_) {
    // 非 TTY（经管道、launch 转发、nohup 启动）：单键输入不可能工作。
    // 调用方必须据此打印提示并退出，而不是空转等一个永远不会来的按键。
    return;
  }
  TerminalState & state = terminal_state();
  if (state.owners == 0) {
    if (::tcgetattr(STDIN_FILENO, &state.original) != 0) {
      is_tty_ = false;
      return;
    }
    struct termios raw = state.original;
    // 只关行缓冲与回显：
    // * 不关 ICANON -> 必须按回车才读得到字符，"按一下存一帧"就无从谈起；
    // * 关掉 ECHO -> 否则按下的字符会插进正在打印的日志中间；
    // * **保留 ISIG** -> Ctrl-C 仍然是 SIGINT。如果连 ISIG 一起关，
    //   Ctrl-C 变成普通字节，工具表现为"按什么都没反应"，只能 kill -9，
    //   而且终端会停在无回显状态（连输命令都看不见）。
    raw.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);
    raw.c_cc[VMIN] = 0;   // 读不到就立刻返回
    raw.c_cc[VTIME] = 0;  // 不要超时等待
    if (::tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) {
      state.saved = false;
      is_tty_ = false;
      return;
    }
    state.saved = true;
  }
  // 每个 Keypress 都是一个所有者：只有最后一个析构时才恢复终端属性，
  // 避免"A 析构把 B 还在用的 raw 模式关掉"。
  ++state.owners;
  owns_raw_mode_ = true;
}

Keypress::~Keypress()
{
  if (!owns_raw_mode_) {
    return;
  }
  TerminalState & state = terminal_state();
  if (state.owners > 0) {
    --state.owners;
  }
  if (state.owners == 0) {
    Keypress::restore_terminal();
  }
}

void Keypress::restore_terminal()
{
  TerminalState & state = terminal_state();
  if (!state.saved) {
    return;
  }
  // 失败也不报错：恢复终端属性不该盖住真正的日志，而且进程退出后内核一般会还原。
  ::tcsetattr(STDIN_FILENO, TCSANOW, &state.original);
  state.saved = false;
  state.owners = 0;
}

std::optional<char> Keypress::poll()
{
  if (!is_tty_) {
    return std::nullopt;
  }
  // select 零超时：工具的循环是"spin 一次 + 看一次键"，绝不能阻塞在这里，
  // 否则回调（图像、camera_info）就会积压在队列里，采到的帧越来越旧。
  fd_set read_set;
  FD_ZERO(&read_set);
  FD_SET(STDIN_FILENO, &read_set);
  struct timeval timeout {};
  timeout.tv_sec = 0;
  timeout.tv_usec = 0;
  const int ready = ::select(STDIN_FILENO + 1, &read_set, nullptr, nullptr, &timeout);
  if (ready <= 0) {
    return std::nullopt;
  }
  char buffer = 0;
  const ssize_t count = ::read(STDIN_FILENO, &buffer, 1);
  if (count <= 0) {
    return std::nullopt;
  }
  return buffer;
}

// ---------------------------------------------------------------------------
// 按键语义
// ---------------------------------------------------------------------------
KeyCommand key_command(const std::optional<char> & key)
{
  if (!key.has_value()) {
    return KeyCommand::NONE;
  }
  const char lower = static_cast<char>(std::tolower(static_cast<unsigned char>(*key)));
  switch (lower) {
    case 'q':
      return KeyCommand::QUIT;
    // 回车也当"采一帧"：raw 模式下按 Enter 拿到的是 '\n'，如果只认空格，
    // 现场会觉得"按了没反应"。
    case 's':
    case ' ':
    case '\n':
    case '\r':
      return KeyCommand::CAPTURE;
    case 'r':
      return KeyCommand::RED;
    case 'b':
      return KeyCommand::BLUE;
    case 'g':
      return KeyCommand::BACKGROUND;
    case 'm':
      return KeyCommand::MIXED;
    default:
      return KeyCommand::UNKNOWN;
  }
}

// ---------------------------------------------------------------------------
// 输出
// ---------------------------------------------------------------------------
void banner(const std::string & title, const std::vector<std::string> & lines)
{
  // 宽度与 Python 版一致（74 个 '='），现场文档与截图里都是这个形状。
  const std::string rule(74, '=');
  std::cout << rule << "\n  " << title << "\n" << rule << "\n";
  for (const std::string & line : lines) {
    std::cout << "  " << line << "\n";
  }
  if (!lines.empty()) {
    std::cout << "\n";
  }
  std::cout.flush();
}

std::string verdict(bool ok, const std::string & good, const std::string & bad)
{
  return std::string(ok ? "[OK] " : "[FAIL] ") + (ok ? good : bad);
}

std::string fixed(double value, int decimals)
{
  const int safe_decimals = std::max(0, std::min(decimals, 9));
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", safe_decimals, value);
  return std::string(buffer);
}

std::string signed_fixed(double value, int decimals)
{
  const int safe_decimals = std::max(0, std::min(decimals, 9));
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%+.*f", safe_decimals, value);
  return std::string(buffer);
}

// ---------------------------------------------------------------------------
// 落盘
// ---------------------------------------------------------------------------
std::filesystem::path suggest_path(const std::filesystem::path & target)
{
  // 与 pathlib 的 with_suffix 等价：
  // * 有后缀（vision.yaml）-> 替换后缀；
  // * 无后缀（config 目录）-> 直接在文件名后面追加。
  const std::string filename = target.filename().string();
  if (filename.empty()) {
    return target;
  }
  if (target.has_extension()) {
    return target.parent_path() / (target.stem().string() + ".suggest.yaml");
  }
  return target.parent_path() / (filename + ".suggest.yaml");
}

bool save_yaml(const std::filesystem::path & path, const YAML::Node & data, std::string & error)
{
  error.clear();
  std::string parent_error;
  if (!ensure_parent_dir(path, parent_error)) {
    error = parent_error;
    return false;
  }
  YAML::Emitter emitter;
  emitter.SetIndent(2);
  // 6 位小数：深度/时间差这类量在 1e-6 以下没有意义，而默认精度会把
  // 0.06 打成 0.059999999999999998，人眼看不懂还会误导"阈值到底是多少"。
  emitter.SetDoublePrecision(6);
  emitter << data;
  if (!emitter.good()) {
    error = "YAML 序列化失败：" + path.string() + "：" + emitter.GetLastError();
    return false;
  }
  std::FILE * handle = std::fopen(path.string().c_str(), "wb");
  if (handle == nullptr) {
    error = "无法写入 " + path.string() + "：" + std::strerror(errno);
    return false;
  }
  const std::string text = emitter.c_str();
  const std::size_t written = std::fwrite(text.data(), 1, text.size(), handle);
  std::fclose(handle);
  if (written != text.size()) {
    error = "写入不完整：" + path.string();
    return false;
  }
  return true;
}

void yaml_fragment_output(
  const std::string & fragment, const std::optional<std::filesystem::path> & target,
  const std::string & section)
{
  std::cout << "— 可粘进 src/action/bringup/nvwa_br_bringup/config/vision.yaml —\n";
  std::cout << fragment;
  if (!fragment.empty() && fragment.back() != '\n') {
    std::cout << "\n";
  }
  if (!target.has_value()) {
    std::cout.flush();
    return;
  }
  const std::filesystem::path suggestion = suggest_path(*target);
  // 头部固定三行：来源、以及"合并后必须重跑哪些检查"。这三行是给人看的约束，
  // 少了它就容易出现"改了外参但没人重跑 selftest"。
  std::string text =
    "# 标定建议值（自动生成，**请人工核对后**再合并进 vision.yaml）\n"
    "# 来源：" + section + "\n"
    "# 合并后务必重跑：ros2 run nvwa_devtools meic_vision_cli --selftest / "
    "meic_vision_profile\n";
  text += fragment;
  std::string error;
  std::FILE * handle = nullptr;
  if (ensure_parent_dir(suggestion, error)) {
    handle = std::fopen(suggestion.string().c_str(), "wb");
  }
  if (handle == nullptr) {
    std::cout << "\n[WARN] 建议文件写入失败：" << suggestion.string() << "（" <<
      (error.empty() ? std::strerror(errno) : error.c_str()) << "）\n";
    std::cout.flush();
    return;
  }
  const std::size_t written = std::fwrite(text.data(), 1, text.size(), handle);
  std::fclose(handle);
  if (written != text.size()) {
    std::cout << "\n[WARN] 建议文件写入不完整：" << suggestion.string() << "\n";
    std::cout.flush();
    return;
  }
  std::cout << "\n已写入建议文件：" << suggestion.string() << "\n";
  std::cout << "核对无误后手工合并到 vision.yaml（保留原有注释与 [WARN] 标记）。\n";
  std::cout.flush();
}

bool ensure_parent_dir(const std::filesystem::path & path, std::string & error)
{
  error.clear();
  const std::filesystem::path parent = path.parent_path();
  if (parent.empty()) {
    return true;
  }
  std::error_code code;
  if (std::filesystem::exists(parent, code)) {
    return true;
  }
  std::filesystem::create_directories(parent, code);
  if (code) {
    error = "无法创建目录 " + parent.string() + "：" + code.message();
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// 时间
// ---------------------------------------------------------------------------
double stamp_to_seconds(std::int32_t sec, std::uint32_t nanosec)
{
  return static_cast<double>(sec) + static_cast<double>(nanosec) * 1e-9;
}

double stamp_to_seconds(const builtin_interfaces::msg::Time & stamp)
{
  return stamp_to_seconds(stamp.sec, stamp.nanosec);
}

double monotonic_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string now_iso8601_seconds()
{
  const std::time_t now = std::time(nullptr);
  std::tm local {};
  ::localtime_r(&now, &local);
  char buffer[32];
  std::strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%S", &local);
  return std::string(buffer);
}

// ---------------------------------------------------------------------------
// ROS 生命周期
// ---------------------------------------------------------------------------
int run_with_lifecycle(int argc, char ** argv, const std::function<int()> & body)
{
  try {
    if (!rclcpp::ok()) {
      rclcpp::init(argc, argv);
    }
  } catch (const std::exception &) {
    // 已经初始化过就继续：与 Python 版 `try: rclpy.init() except: pass` 等价。
  }
  // 终端可能处在 raw 模式；Ctrl-C 走的是信号 -> rclcpp 的 shutdown 回调，
  // 不一定会经过 Keypress 的析构，所以这里也挂一份恢复动作。
  rclcpp::on_shutdown([]() { Keypress::restore_terminal(); });

  int code = 0;
  try {
    code = body();
  } catch (const rclcpp::exceptions::RCLError &) {
    // 上下文已在信号处理里关闭：这是"正常停止"，不是故障。静默。
    code = 0;
  } catch (const std::exception & error) {
    // 真正的故障还是要看得见，但只打一行，不带栈。
    std::fprintf(stderr, "\n[ERROR] %s\n", error.what());
    code = 1;
  }
  Keypress::restore_terminal();
  try {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  } catch (const std::exception &) {
    // 上下文可能已被信号处理关闭；这里再抛一次不该盖住真正的日志。
  }
  return code;
}

NodeSpinner::NodeSpinner(const rclcpp::Node::SharedPtr & node)
{
  if (node) {
    executor_.add_node(node);
  }
}

bool NodeSpinner::spin_once(std::chrono::milliseconds timeout)
{
  if (!rclcpp::ok()) {
    return false;
  }
  try {
    executor_.spin_once(timeout);
  } catch (const rclcpp::exceptions::RCLError &) {
    // 等待过程中上下文被关闭（Ctrl-C）：让调用方干净地跳出循环。
    return false;
  }
  return rclcpp::ok();
}

// ---------------------------------------------------------------------------
// 文本参数解析
// ---------------------------------------------------------------------------
std::optional<std::vector<int>> parse_int_list(const std::string & text, char separator)
{
  std::vector<int> values;
  std::string token;
  for (const char character : text) {
    if (character == separator) {
      int parsed = 0;
      if (!to_int(token, parsed)) {
        return std::nullopt;
      }
      values.push_back(parsed);
      token.clear();
      continue;
    }
    token.push_back(character);
  }
  int parsed = 0;
  if (!to_int(token, parsed)) {
    return std::nullopt;
  }
  values.push_back(parsed);
  return values;
}

std::optional<std::pair<int, int>> parse_pattern(const std::string & text)
{
  std::string lowered = text;
  std::transform(lowered.begin(), lowered.end(), lowered.begin(),
    [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
  const std::optional<std::vector<int>> parts = parse_int_list(lowered, 'x');
  if (!parts.has_value() || parts->size() != 2) {
    return std::nullopt;
  }
  const int columns = (*parts)[0];
  const int rows = (*parts)[1];
  // 少于 4 个内角点解不出外参/内参（calibrateCamera 至少要 4 个对应点）；
  // 单行/单列的"棋盘"没有任何约束力，直接拒绝。
  if (columns < 2 || rows < 2) {
    return std::nullopt;
  }
  return std::make_pair(columns, rows);
}

std::optional<std::array<int, 4>> parse_roi(const std::string & text)
{
  const std::optional<std::vector<int>> parts = parse_int_list(text, ',');
  if (!parts.has_value() || parts->size() != 4) {
    return std::nullopt;
  }
  if ((*parts)[2] <= 0 || (*parts)[3] <= 0) {
    return std::nullopt;
  }
  return std::array<int, 4>{{(*parts)[0], (*parts)[1], (*parts)[2], (*parts)[3]}};
}
}  // namespace nvwa::bringup

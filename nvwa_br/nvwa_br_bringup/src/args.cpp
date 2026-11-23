#include "nvwa_br_bringup/args.hpp"
#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <stdexcept>

namespace nvwa::bringup
{
bool to_int(const std::string & text, int & value)
{
  if (text.empty()) 
  {
    return false;
  }
  // std::stoi 会接受 "12abc"（只解析前缀）并抛异常表达失败；这里要的是
  // "整段必须都是数字"，因此手工核对 end 指针。
  errno = 0;
  const char * begin = text.c_str();
  char * end = nullptr;
  const long parsed = std::strtol(begin, &end, 10);
  if (errno != 0 || end == begin || (end != nullptr && *end != '\0')) {
    return false;
  }
  if (parsed < -2147483647L - 1L || parsed > 2147483647L) {
    return false;
  }
  value = static_cast<int>(parsed);
  return true;
}

bool to_double(const std::string & text, double & value)
{
  if (text.empty()) {
    return false;
  }
  errno = 0;
  const char * begin = text.c_str();
  char * end = nullptr;
  const double parsed = std::strtod(begin, &end);
  if (errno != 0 || end == begin || (end != nullptr && *end != '\0')) {
    return false;
  }
  // 命令行里写 nan/inf 在几何计算里是纯粹的陷阱（比例、夹角全都会被污染），
  // 与其让它悄悄传下去，不如在这里判成参数错误。
  if (!(parsed == parsed) || parsed > 1e308 || parsed < -1e308) {
    return false;
  }
  value = parsed;
  return true;
}

ArgParser::ArgParser(std::string program, std::string description)
: program_(std::move(program)), description_(std::move(description))
{
}

void ArgParser::add_option(std::string name, std::string help, std::string default_value)
{
  Spec spec;
  spec.name = std::move(name);
  spec.help = std::move(help);
  spec.kind = Kind::OPTION;
  spec.default_value = std::move(default_value);
  values_[spec.name] = spec.default_value;
  specs_.push_back(std::move(spec));
}

void ArgParser::add_flag(std::string name, std::string help)
{
  Spec spec;
  spec.name = std::move(name);
  spec.help = std::move(help);
  spec.kind = Kind::FLAG;
  flags_[spec.name] = false;
  specs_.push_back(std::move(spec));
}

void ArgParser::add_repeat(std::string name, std::string help)
{
  Spec spec;
  spec.name = std::move(name);
  spec.help = std::move(help);
  spec.kind = Kind::REPEAT;
  repeats_[spec.name] = {};
  specs_.push_back(std::move(spec));
}

const ArgParser::Spec * ArgParser::find(const std::string & name) const
{
  for (const Spec & spec : specs_) {
    if (spec.name == name) {
      return &spec;
    }
  }
  return nullptr;
}

ArgParser::Result ArgParser::parse(int argc, char ** argv, std::string & error)
{
  error.clear();
  for (int index = 1; index < argc; ++index) {
    const std::string token = argv[index] != nullptr ? argv[index] : "";
    if (token == "-h" || token == "--help") {
      return Result::HELP;
    }
    // ROS 2 的 `--ros-args -p foo:=bar` 由 rclcpp 自己解析：这里必须原样跳过，
    // 否则 `ros2 run ... --ros-args -p x:=1` 会被判成"未知参数"。
    if (token == "--ros-args") {
      break;
    }
    if (token.rfind("--", 0) != 0) {
      error = "多余的参数：" + token + "（本工具只接受 --选项，用 --help 查看全部）";
      return Result::ERROR;
    }
    std::string name = token.substr(2);
    std::string inline_value;
    bool has_inline_value = false;
    const std::string::size_type equal = name.find('=');
    if (equal != std::string::npos) {
      inline_value = name.substr(equal + 1);
      name = name.substr(0, equal);
      has_inline_value = true;
    }
    const Spec * spec = find(name);
    if (spec == nullptr) {
      error = "未知参数：--" + name + "（用 --help 查看全部参数）";
      return Result::ERROR;
    }
    if (spec->kind == Kind::FLAG) {
      // `--verify-only=1` 这类写法在 argparse 里是非法的，这里同样拒绝：
      // 静默接受会让人以为传进去的值生效了。
      if (has_inline_value) {
        error = "--" + name + " 是开关，不接受取值";
        return Result::ERROR;
      }
      flags_[name] = true;
      continue;
    }
    std::string value = inline_value;
    if (!has_inline_value) {
      if (index + 1 >= argc) {
        error = "--" + name + " 需要一个值";
        return Result::ERROR;
      }
      value = argv[++index] != nullptr ? argv[index] : "";
    }
    if (spec->kind == Kind::REPEAT) {
      repeats_[name].push_back(value);
    } else {
      values_[name] = value;
    }
  }
  return Result::OK;
}

std::string ArgParser::help_text() const
{
  // 两列排版：左列是"选项 + 占位符"，右列是说明。宽度按最长左列自适应，
  // 但上限 30 —— 超长说明宁可换行也不要挤成看不清的一大片。
  std::vector<std::pair<std::string, std::string>> rows;
  rows.emplace_back("-h, --help", "打印本帮助");
  for (const Spec & spec : specs_) {
    std::string left = "--" + spec.name;
    if (spec.kind == Kind::OPTION) {
      left += " <值>";
    } else if (spec.kind == Kind::REPEAT) {
      left += " <值>（可多次）";
    }
    std::string right = spec.help;
    if (spec.kind == Kind::OPTION && !spec.default_value.empty()) {
      right += "（默认 " + spec.default_value + "）";
    }
    rows.push_back({left, right});
  }
  std::size_t width = 0;
  for (const auto & row : rows) {
    width = std::max(width, row.first.size());
  }
  width = std::min<std::size_t>(width, 30);

  std::string text = "用法：" + program_ + " [选项]\n\n" + description_ + "\n\n选项：\n";
  for (const auto & row : rows) {
    text += "  " + row.first;
    if (row.first.size() >= width) {
      text += "\n" + std::string(2 + width + 2, ' ');
    } else {
      text += std::string(2 + width - row.first.size(), ' ');
    }
    text += row.second + "\n";
  }
  return text;
}

const std::string & ArgParser::get(const std::string & name) const
{
  const auto iterator = values_.find(name);
  if (iterator == values_.end()) {
    throw std::out_of_range("未声明的选项：" + name);
  }
  return iterator->second;
}

bool ArgParser::flag(const std::string & name) const
{
  const auto iterator = flags_.find(name);
  return iterator != flags_.end() && iterator->second;
}

const std::vector<std::string> & ArgParser::values(const std::string & name) const
{
  static const std::vector<std::string> empty;
  const auto iterator = repeats_.find(name);
  if (iterator == repeats_.end()) {
    return empty;
  }
  return iterator->second;
}
}  // namespace nvwa::bringup

// 现场工具的参数解析：与 Python 版 argparse 的**行为对齐**，而不是复刻它的实现。
//
// 为什么自己写一个而不是引入第三方 CLI 库：
// 1. 五个工具的选项集合固定（十来个），需求只有"取值 / 布尔 / 可重复 / 自动 --help"；
// 2. `--help` 必须在 `rclcpp::init` **之前**就能工作 —— 没有 ROS、没有相机、
//    甚至没有终端的环境里也要能看到用法（现场最常见的求助就是"这工具怎么用"）；
// 3. 解析逻辑是纯字符串处理，可以脱离 ROS 单测（见 test/test_script_util.cpp）。
#pragma once

#include <map>
#include <string>
#include <vector>

namespace nvwa::bringup
{
bool to_int(const std::string & text, int & value);

bool to_double(const std::string & text, double & value);

class ArgParser
{
public:
  enum class Result { OK, HELP, ERROR };

  ArgParser(std::string program, std::string description);

  void add_option(std::string name, std::string help, std::string default_value = "");
  void add_flag(std::string name, std::string help);
  void add_repeat(std::string name, std::string help);

  Result parse(int argc, char ** argv, std::string & error);

  std::string help_text() const;

  const std::string & get(const std::string & name) const;
  bool flag(const std::string & name) const;
  const std::vector<std::string> & values(const std::string & name) const;

private:
  enum class Kind { OPTION, FLAG, REPEAT };

  struct Spec {
    std::string name;
    std::string help;
    Kind kind = Kind::OPTION;
    std::string default_value;
  };

  const Spec * find(const std::string & name) const;

  std::string program_;
  std::string description_;
  std::vector<Spec> specs_;
  std::map<std::string, std::string> values_;
  std::map<std::string, bool> flags_;
  std::map<std::string, std::vector<std::string>> repeats_;
};
}  // namespace nvwa::bringup

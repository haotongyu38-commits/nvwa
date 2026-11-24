// 终端彩色面板：把一帧事实渲染成人类能一眼看懂的东西。
//
// 它是**调试工具**，不参与任何判定。设计目标是"赛后能看懂当时发生了什么"：
//
// * 世界状态表按"槽组 -> 槽位"平铺，UNKNOWN 用暗色，EMPTY 用灰色，
//   有效事实按队伍色着色 —— 一眼能看出"哪些还不知道"。
// * 事件行带条号，便于直接翻规则。
// * 状态行的字母代号与 TowerState 一一对应，不引入新词汇。
//
// 渲染与本包其它模块的耦合只有 PerceptionSnapshot / SlotRecord 两个只读结构，
// 因此它可以在离线回放工具里单独使用。
#pragma once

#include <string>
#include <vector>

#include "nvwa_facts/types.hpp"

namespace nvwa::facts
{
namespace terminal
{
struct Palette {
  static constexpr const char * RESET = "\033[0m";
  static constexpr const char * BOLD = "\033[1m";
  static constexpr const char * DIM = "\033[2m";
  static constexpr const char * RED = "\033[91m";
  static constexpr const char * BLUE = "\033[94m";
  static constexpr const char * GREEN = "\033[92m";
  static constexpr const char * YELLOW = "\033[93m";
  static constexpr const char * CYAN = "\033[96m";
  static constexpr const char * MAGENTA = "\033[95m";
  static constexpr const char * GREY = "\033[90m";
};

struct StartupCheck {
  std::string name;
  std::string state;
  std::string detail;
};

struct StartupInputs {
  bool config_ok = false;
  std::string backend = "python";
  int slot_count = 0;
  bool depth_ready = false;
  bool odom_ready = false;
  bool tf_map_ready = false;
  std::string team = "RED";
};

std::vector<StartupCheck> startup_checks(const StartupInputs & inputs);

class TerminalDashboard
{
public:
  explicit TerminalDashboard(bool use_color = true);

  bool use_color() const;
  void set_use_color(bool use_color);

  std::string banner() const;

  std::string snapshot(const PerceptionSnapshot & snapshot) const;

  std::string rules_summary() const;

  void print_banner() const;

  void play_startup(
    const std::vector<StartupCheck> & checks = {}, bool animate = true,
    double sweep_seconds = 0.55, double line_seconds = 0.10, int width = 62) const;

private:
  std::string paint(const char * color, const std::string & text) const;
  std::string describe_piece(const PieceObservation & item) const;
  std::string describe_tower(const TowerObservation & item) const;
  std::string describe_record(const SlotRecord & record) const;
  std::string describe_event(const VisionEvent & event) const;

  bool use_color_ = true;
};
}  // namespace terminal
}  // namespace nvwa::facts

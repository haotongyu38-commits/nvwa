#include "nvwa_facts/terminal.hpp"

#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>

#include "nvwa_facts/rules.hpp"

namespace nvwa::facts
{
namespace terminal
{
namespace
{
constexpr const char * kCyanBold = "\033[96m\033[1m";
constexpr const char * kMagentaBold = "\033[95m\033[1m";
constexpr const char * kGreenBold = "\033[92m\033[1m";

std::string fixed(double value, int decimals)
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
  return buffer;
}

std::string trimmed(double value, int decimals)
{
  std::string text = fixed(value, decimals);
  if (text.find('.') != std::string::npos) {
    while (!text.empty() && text.back() == '0') {
      text.pop_back();
    }
    if (!text.empty() && text.back() == '.') {
      text.pop_back();
    }
  }
  return text;
}

std::string pad(std::string text, std::size_t width)
{
  if (text.size() < width) {
    text.append(width - text.size(), ' ');
  }
  return text;
}

bool contains(const std::string & haystack, const char * needle)
{
  return haystack.find(needle) != std::string::npos;
}
}  // namespace

TerminalDashboard::TerminalDashboard(bool use_color)
: use_color_(use_color)
{
}

bool TerminalDashboard::use_color() const
{
  return use_color_;
}

void TerminalDashboard::set_use_color(bool use_color)
{
  use_color_ = use_color;
}

std::string TerminalDashboard::paint(const char * color, const std::string & text) const
{
  if (!use_color_) {
    return text;
  }
  return std::string(color) + text + Palette::RESET;
}

std::string TerminalDashboard::banner() const
{
  const std::string title = "MEIC_vision · BR 感知事实服务";
  const std::array<double, 2> spacings = rules::TOWER.center_spacings_m();
  std::vector<std::string> lines;
  lines.push_back(
    paint(kCyanBold, "╔══════════════════════════════════════════════════════════════╗"));
  lines.push_back(paint(kCyanBold, "║  " + title));
  lines.push_back(
    paint(kCyanBold, "╠══════════════════════════════════════════════════════════════╣"));
  lines.push_back(
    "║  规则版本 V2（3.1.2 时长 " + fixed(rules::MATCH.duration_s, 0) + "s；" +
    "3.4.4 BR 携带 <=" + std::to_string(rules::ROBOT.br_max_items) + " 件）");
  lines.push_back(
    "║  塔模型 350/350/200 = " + fixed(rules::TOWER.total_height_m(), 2) + " m；" +
    "层心距 (" + trimmed(spacings[0], 3) + ", " + trimmed(spacings[1], 3) + ")");
  lines.push_back("║  塔顶初态「某一侧面向上」(4.1.4) -> 封顶前必须翻转 (3.5.8)");
  lines.push_back(
    paint(kCyanBold, "╚══════════════════════════════════════════════════════════════╝"));
  std::string text;
  for (std::size_t index = 0; index < lines.size(); ++index) {
    text += (index == 0 ? "" : "\n") + lines[index];
  }
  return text;
}

std::string TerminalDashboard::snapshot(const PerceptionSnapshot & snapshot) const
{
  std::vector<std::string> lines;
  lines.push_back(paint(
    kMagentaBold, "┌─ 感知快照 ───────────────────────────────────────────────────┐"));

  {
    std::ostringstream stream;
    stream << "│ t=" << std::fixed << std::setw(10) << std::setprecision(3) << snapshot.stamp_s
           << "s   pieces=" << std::setw(2) << snapshot.pieces.size()
           << "  towers=" << std::setw(2) << snapshot.towers.size()
           << "  world=" << std::setw(2) << snapshot.world.size()
           << "  events=" << std::setw(2) << snapshot.events.size() << "  │";
    lines.push_back(stream.str());
  }

  if (!snapshot.pieces.empty()) {
    lines.push_back("│ " + paint(Palette::BOLD, "传递区/手中件"));
    for (const PieceObservation & item : snapshot.pieces) {
      lines.push_back("│   " + describe_piece(item));
    }
  }

  if (!snapshot.towers.empty()) {
    lines.push_back("│ " + paint(Palette::BOLD, "建塔处"));
    for (const TowerObservation & item : snapshot.towers) {
      lines.push_back("│   " + describe_tower(item));
    }
  }

  if (!snapshot.world.empty()) {
    lines.push_back("│ " + paint(Palette::BOLD, "世界状态表（只列非 UNKNOWN）"));
    std::vector<SlotRecord> known;
    for (const SlotRecord & record : snapshot.world) {
      if (record.state != "UNKNOWN") {
        known.push_back(record);
      }
    }
    if (known.empty()) {
      lines.push_back("│   " + paint(Palette::DIM, "（全部 UNKNOWN —— 尚未观测，属正常）"));
    }
    const std::size_t limit = std::min<std::size_t>(known.size(), 12);
    for (std::size_t index = 0; index < limit; ++index) {
      lines.push_back("│   " + describe_record(known[index]));
    }
  }

  if (!snapshot.events.empty()) {
    lines.push_back("│ " + paint(Palette::BOLD, "事件（边沿触发）"));
    const std::size_t limit = std::min<std::size_t>(snapshot.events.size(), 6);
    for (std::size_t index = 0; index < limit; ++index) {
      lines.push_back("│   " + describe_event(snapshot.events[index]));
    }
  }

  lines.push_back(paint(
    kMagentaBold, "└──────────────────────────────────────────────────────────────┘"));
  std::string text;
  for (std::size_t index = 0; index < lines.size(); ++index) {
    text += (index == 0 ? "" : "\n") + lines[index];
  }
  return text;
}

std::string TerminalDashboard::describe_piece(const PieceObservation & item) const
{
  const std::string color_name = to_string(item.color);
  const char * paint_color = Palette::GREY;
  if (color_name == "RED") {
    paint_color = Palette::RED;
  } else if (color_name == "BLUE") {
    paint_color = Palette::BLUE;
  }

  const Vec3 & pose = item.top_pose.position;
  std::ostringstream stream;
  stream << std::showpos << std::fixed << std::setprecision(3);
  std::vector<std::string> parts;
  parts.push_back(paint(paint_color, item.id));
  parts.push_back(to_string(item.kind));
  parts.push_back(paint(paint_color, color_name));
  stream << "顶心=(" << pose.x << "," << pose.y << "," << pose.z << ")";
  parts.push_back(stream.str());
  parts.push_back("conf=" + fixed(item.confidence, 2));
  parts.push_back(label(item.source_level));

  if (item.kind == PieceKind::TOP_200) {
    parts.push_back("朝上=" + to_string(item.up_face));
    if (item.flip.has_value() && item.flip->needed) {
      parts.push_back(
        paint(Palette::YELLOW, "需翻转->" + to_string(item.flip->target_color)));
    } else if (usable_for_scoring(item.up_face)) {
      parts.push_back(paint(Palette::GREEN, "可直接封顶"));
    }
  }
  if (item.stack_index != 0) {
    parts.push_back("下层压 " + std::to_string(item.stack_index) + " 件");
  }
  if (!item.graspable()) {
    parts.push_back(paint(Palette::DIM, "不可抓"));
  }

  std::string text;
  for (std::size_t index = 0; index < parts.size(); ++index) {
    text += (index == 0 ? "" : " ") + parts[index];
  }
  return text;
}

std::string TerminalDashboard::describe_tower(const TowerObservation & item) const
{
  const std::string state = to_string(item.state);
  const char * paint_color = Palette::YELLOW;
  if (state == "COMPLETE") {
    paint_color = Palette::GREEN;
  } else if (state == "WRONG_ORDER" || state == "OCCUPIED_OR_INVALID") {
    paint_color = Palette::RED;
  } else if (state == "UNKNOWN") {
    paint_color = Palette::DIM;
  } else if (state == "EMPTY") {
    paint_color = Palette::GREY;
  }
  const std::string verticality =
    item.verticality_valid ? (fixed(item.verticality_deg, 2) + "°") : "n/a";
  std::string text = pad(item.slot.id, 14);
  text += paint(paint_color, pad(state, 28));
  text += "h=" + fixed(item.height_m, 3) + "m ";
  text += "顶层宽=" + fixed(item.top_edge_m, 3) + "m ";
  text += "垂直度=" + verticality + " ";
  text += "顶面=" + to_string(item.top_face) + " ";
  text += "归属=" + to_string(item.is_whole_tower_of());
  return text;
}

std::string TerminalDashboard::describe_record(const SlotRecord & record) const
{
  const char * paint_color = (record.state == "EMPTY") ? Palette::GREY : Palette::CYAN;
  std::ostringstream ttl;
  ttl << std::defaultfloat << record.ttl_s;
  return record.group + "/" + pad(record.slot_id, 14) + paint(paint_color, pad(record.state, 34)) +
         "conf=" + fixed(record.confidence, 2) + " " + label(record.source_level) + " ttl=" +
         ttl.str() + "s";
}

std::string TerminalDashboard::describe_event(const VisionEvent & event) const
{
  const std::string code = to_string(event.code);
  const char * paint_color = Palette::YELLOW;
  if (code == "LAYER_OK" || code == "TOWER_OK" || code == "STONE_SEATED") {
    paint_color = Palette::GREEN;
  } else if (contains(code, "MISMATCH") || contains(code, "WRONG") || contains(code, "OCCUPIED")) {
    paint_color = Palette::RED;
  }
  return paint(paint_color, pad(code, 28)) + pad(event.source_id, 14) + event.detail;
}

std::string TerminalDashboard::rules_summary() const
{
  std::vector<std::string> lines;
  lines.push_back(paint(Palette::BOLD, "与视觉相关的 V2 条款"));
  const std::vector<std::pair<std::string, std::string>> entries = {
    {"TR 取货（BR 不去储存区/棋盘）", rules::CLAUSE.at("tr_pickup")},
    {"交接只在传递区", rules::CLAUSE.at("handover")},
    {"BR 携带上限 2 件", rules::CLAUSE.at("br_capacity")},
    {"塔顶初始侧面向上", rules::CLAUSE.at("top_initial_pose")},
    {"塔顶得分归顶面颜色", rules::CLAUSE.at("top_scoring_by_face")},
    {"允许翻转塔顶", rules::CLAUSE.at("top_flip_allowed")},
    {"建塔顺序 塔基->中段->塔顶", rules::CLAUSE.at("tower_order")},
    {"保护法则是五色石资格", rules::CLAUSE.at("protection")},
  };
  for (const auto & entry : entries) {
    lines.push_back("  " + pad(entry.first, 28) + " " + entry.second);
  }
  std::string text;
  for (std::size_t index = 0; index < lines.size(); ++index) {
    text += (index == 0 ? "" : "\n") + lines[index];
  }
  return text;
}

void TerminalDashboard::print_banner() const
{
  std::cout << banner() << std::endl;
}

void TerminalDashboard::play_startup(
  const std::vector<StartupCheck> & checks, bool animate, double sweep_seconds,
  double line_seconds, int width) const
{
  const bool interactive = animate && (::isatty(STDOUT_FILENO) != 0);
  const std::vector<std::string> logo = {
    "███╗   ███╗███████╗██╗ ██████╗",
    "████╗ ████║██╔════╝██║██╔════╝",
    "██╔████╔██║█████╗  ██║██║     ",
    "██║╚██╔╝██║██╔══╝  ██║██║     ",
    "██║ ╚═╝ ██║███████╗██║╚██████╗",
    "╚═╝     ╚═╝╚══════╝╚═╝ ╚═════╝",
  };
  const auto sleep_seconds = [](double seconds) {
      if (seconds <= 0.0) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
    };

  std::cout << std::endl;
  for (const std::string & line : logo) {
    std::cout << "  " << paint(kCyanBold, line) << std::endl;
    if (interactive) {
      sleep_seconds(line_seconds * 0.45);
    }
  }
  std::cout << "  " << paint(Palette::DIM, "女娲补天 · BR 视觉栈 —— 只发布事实") << std::endl;
  std::cout << std::endl;

  if (interactive && sweep_seconds > 0.0) {
    const int steps = 26;
    for (int index = 0; index <= steps; ++index) {
      std::string filled;
      std::string empty;
      for (int count = 0; count < index; ++count) {
        filled += "█";
      }
      for (int count = index; count < steps; ++count) {
        empty += "░";
      }
      const int percent = static_cast<int>(
        static_cast<double>(index) / static_cast<double>(steps) * 100.0);
      char buffer[64];
      std::snprintf(buffer, sizeof(buffer), "%3d%%", percent);
      std::cout << "\r  " << paint(Palette::CYAN, filled) << paint(Palette::GREY, empty) << "  "
                << (index < steps ? "初始化" : "就绪  ") << buffer << std::flush;
      sleep_seconds(sweep_seconds / static_cast<double>(steps));
    }
    std::cout << "\r" << std::string(static_cast<std::size_t>(width) + 24, ' ') << "\r";
  }

  for (const StartupCheck & check : checks) {
    const char * paint_color = Palette::YELLOW;
    const char * mark = "[..]";
    if (check.state == "ok") {
      paint_color = Palette::GREEN;
      mark = "[OK]";
    } else if (check.state == "warn") {
      paint_color = Palette::RED;
      mark = "[FAIL]";
    }
    const int padding_length =
      std::max(2, width - static_cast<int>(check.name.size()) * 2 - 4);
    const std::string padding(static_cast<std::size_t>(padding_length), '.');
    std::cout << "  " << paint(paint_color, mark) << " " << check.name << " "
              << paint(Palette::DIM, padding) << " "
              << (check.detail.empty() ? "" : paint(Palette::GREY, check.detail)) << std::endl;
    if (interactive) {
      sleep_seconds(line_seconds);
    }
  }

  std::vector<std::string> problems;
  std::vector<std::string> pending;
  for (const StartupCheck & check : checks) {
    if (check.state == "warn") {
      problems.push_back(check.name);
    } else if (check.state == "pending") {
      pending.push_back(check.name);
    }
  }
  const auto join = [](const std::vector<std::string> & values) {
      std::string joined;
      for (std::size_t index = 0; index < values.size(); ++index) {
        joined += (index == 0 ? "" : ", ") + values[index];
      }
      return joined;
    };

  std::cout << std::endl;
  if (!problems.empty()) {
    std::cout << "  " << paint(
      Palette::YELLOW,
      "注意：" + std::to_string(problems.size()) + " 项有问题 -> " + join(problems)) << std::endl;
    std::cout << "  " << paint(Palette::GREY, "  节点仍会运行，但对应能力不可用（详见上面每一行）")
              << std::endl;
  } else {
    std::cout << "  " << paint(kGreenBold, "READY") << "  "
              << paint(Palette::GREY, "只发布事实；不选目标、不发动作、不碰串口") << std::endl;
    if (!pending.empty()) {
      std::cout << "  " << paint(
        Palette::GREY,
        "  [..] " + std::to_string(pending.size()) + " 项等待数据：" + join(pending)) << std::endl;
    }
  }
  std::cout << std::endl;
}

std::vector<StartupCheck> startup_checks(const StartupInputs & inputs)
{
  std::vector<StartupCheck> checks;
  checks.push_back(
    {"规则与配置",
      inputs.config_ok ? "ok" : "warn",
      inputs.config_ok
        ? (std::string(rules::RULEBOOK_VERSION) + " · " + std::to_string(inputs.slot_count) +
           " 个槽位 · 本队 " + inputs.team)
        : "配置加载失败"});
  checks.push_back(
    {"2D 图像后端",
      inputs.backend == "cv2" ? "ok" : "warn",
      inputs.backend == "cv2" ? "cv2 向量化" : "纯 Python 回退（每帧慢约 400 ms）"});
  checks.push_back(
    {"深度/彩色输入",
      inputs.depth_ready ? "ok" : "pending",
      inputs.depth_ready ? "已收到" : "等待话题"});
  checks.push_back(
    {"内参 camera_info",
      inputs.depth_ready ? "ok" : "pending",
      inputs.depth_ready ? "运行时覆盖配置默认值" : "等待话题"});
  checks.push_back(
    {"里程计 odom",
      inputs.odom_ready ? "ok" : "pending",
      inputs.odom_ready
        ? "I1 静止判定可用"
        : "缺失时所有事实会是 UNKNOWN（跑 fake_odom）"});
  checks.push_back(
    {"map->base_link TF",
      inputs.tf_map_ready ? "ok" : "warn",
      inputs.tf_map_ready ? "SLOT/HOLE/BALL 可用" : "缺失 -> 只能用 TRANSFER/BOX"});
  return checks;
}
}  // namespace terminal
}  // namespace nvwa::facts

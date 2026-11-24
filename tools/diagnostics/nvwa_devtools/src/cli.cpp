// 命令行入口的实现：flag 解析 + 五个子命令 + 赛前自检。
//
// 每个自检项都对应一次真实事故类型，见 run_selftest 的注释。**只报告不修改**：
// 自检绝不能"顺手把配置改对"，否则现场会得到一台行为与配置文件不符的机器。
#include "nvwa_devtools/cli.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/terminal.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/budget.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_br_perception_core/preprocess.hpp"
#include "nvwa_devtools/demo.hpp"
#include "nvwa_devtools/profile.hpp"

namespace nvwa::devtools
{
namespace
{
namespace common = nvwa::facts;
namespace core = nvwa::perception;

const char * const kUsage =
  "usage: meic_vision [-h] [--demo] [--budget] [--rules] [--selftest] [--profile]\n"
  "                   [--config CONFIG]\n";

std::string help_text()
{
  std::string text = kUsage;
  text += "\nRoboCon 女娲补天 BR 感知事实服务（只发布事实，不决策、不控制）\n\n";
  text += "options:\n";
  text += "  -h, --help       show this help message and exit\n";
  text += "  --demo           离线演示：用合成点云跑通整条事实链\n";
  text += "  --budget         打印 180 s 节拍账（V3 规则）\n";
  text += "  --rules          打印 V3 规则到视觉判据的映射\n";
  text += "  --selftest       配置与规则一致性自检\n";
  text += "  --profile        每帧各阶段耗时与 20 Hz 预算门禁\n";
  text += "  --config CONFIG  配置文件路径；留空则自动回退到 bringup 包内的 vision.yaml\n";
  return text;
}

bool nearly_equal(double value, double expected)
{
  return std::fabs(value - expected) < 1e-9;
}

std::string python_list(const std::vector<std::string> & items)
{
  std::string text = "[";
  for (std::size_t index = 0; index < items.size(); ++index) {
    if (index != 0U) {
      text += ", ";
    }
    text += "\'" + items[index] + "\'";
  }
  text += "]";
  return text;
}

std::string fixed_text(double value, int precision)
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", precision, value);
  return std::string(buffer);
}
}  // namespace

int run_selftest(const std::optional<std::string> & config_path)
{
  namespace rules = common::rules;

  std::vector<std::string> failures;
  const auto check = [&failures](bool condition, const std::string & message) {
      if (condition) {
        std::cout << "  [OK]   " << message << "\n";
      } else {
        std::cout << "  [FAIL] " << message << "\n";
        failures.push_back(message);
      }
    };

  std::string resolved;
  try {
    resolved = common::config::resolve_config_path(config_path);
  } catch (const std::exception & error) {
    std::cout << "== MEIC_vision 自检 ==\n";
    std::cout << "配置文件：（未找到）\n";
    std::cout << "  [FAIL] 配置加载失败：" << error.what() << "\n";
    return 1;
  }
  std::cout << "== MEIC_vision 自检 ==\n";
  std::cout << "配置文件：" << resolved << "\n";

  common::config::VisionConfig config;
  try {
    config = common::config::VisionConfig::from_yaml(resolved, common::TeamColor::RED);
  } catch (const std::exception & error) {
    // 自检要把异常变成可读输出：抛出去会让现场只看到 terminate，看不到是哪一项。
    std::cout << "  [FAIL] 配置加载失败：" << error.what() << "\n";
    return 1;
  }

  // 1) 塔模型层心距。写成 0.350/0.350 会让**每一座搭好的三层塔都被判失败**（残差 75 mm）。
  {
    const std::array<double, 2> spacings = rules::TOWER.center_spacings_m();
    check(
      nearly_equal(spacings[0], 0.350) && nearly_equal(spacings[1], 0.275),
      "塔模型层心距 = (" + fixed_text(spacings[0], 3) + ", " + fixed_text(spacings[1], 3) +
      ")（应为 (0.350, 0.275)）");
  }
  check(nearly_equal(rules::TOWER.total_height_m(), 0.900), "三层总高 = 0.900 m（术语 22）");

  // 2) 世界槽位里不能出现 storage / board（3.4.1：那是 TR 的职责）。
  //    出现了会让行为树派出"去棋盘拿塔顶"这种非法任务。
  {
    std::vector<std::string> forbidden;
    for (const auto & item : config.world_slots) {
      if (rules::BR_FORBIDDEN_REGIONS.count(item.first) != 0U) {
        forbidden.push_back(item.first);
      }
    }
    std::vector<std::string> groups;
    for (const auto & item : config.world_slots) {
      groups.push_back(item.first);
    }
    check(
      forbidden.empty(),
      "世界槽位不含 TR 职责区域（当前：" + python_list(groups) + "）");
  }

  // 3) 面级判据顺序。pure_dominance <= mixed_high 时"半红半蓝"会被判成纯色 -> 8.1.4 送分。
  {
    const common::config::FaceColorThresholds & face = config.cameras.face;
    check(
      face.pure_dominance > face.mixed_high,
      "面级判据 pure_dominance(" + fixed_text(face.pure_dominance, 2) + ") > mixed_high(" +
      fixed_text(face.mixed_high, 2) + ")");
  }

  core::VisionPipeline pipeline(config, common::TeamColor::RED);

  // 4) 七个算子都能构造，且各自的"真值先验"与规则表一致。
  //    只检查"非空"是没有意义的（C++ 里按值成员不可能为空），所以这里检查它们
  //    真正持有的规则尺寸 —— 那才是"摸到了错误的配置块"会暴露的地方。
  {
    const bool box_ok = nearly_equal(pipeline.box().edge_m(), rules::FOUNDATION.max_edge_m());
    const bool top_ok = nearly_equal(pipeline.top_face().edge_m(), rules::TOP.max_edge_m());
    const bool hole_ok =
      nearly_equal(pipeline.hole().radius_m(), rules::FIELD.central_base_hole_radius_m());
    const bool ball_ok = nearly_equal(pipeline.ball().radius_m(), rules::STONE_DIAMETER_M / 2.0);
    const bool slot_ok = config.operators.slot.max_verticality_deg > 0.0;
    const bool logo_ok = config.operators.logo.min_score > 0.0 &&
      config.operators.logo.max_age_ms > 0.0;
    const bool transfer_ok = config.operators.transfer.max_components > 0;
    check(
      box_ok && top_ok && hole_ok && ball_ok && slot_ok && logo_ok && transfer_ok,
      "六个算子 + O_transfer 均已构造（边长/半径与规则表一致）");
  }

  // 5) 翻转轴回代：n=+X 时绕 normalize(n×Z) 转 90° 必须落到 +Z。
  //    符号写反会把目标色转到地下，而两种写法都"看起来对"。
  {
    const common::Vec3 normal(1.0, 0.0, 0.0);
    const common::Vec3 axis = normal.cross(common::Z_AXIS).normalized();
    const common::Vec3 rotated = common::geometry::rotate_about_axis(normal, axis, 90.0);
    const double residual = rotated.angle_to_deg(common::Z_AXIS);
    char buffer[128];
    std::snprintf(
      buffer, sizeof(buffer), "翻转轴 n×Z 回代：+X 面转 90° 后与 +Z 夹角 %.3f°", residual);
    check(residual < 1e-6, std::string(buffer));
  }

  check(
    config.team == common::TeamColor::RED || config.team == common::TeamColor::BLUE,
    "队伍颜色 = " + common::to_string(config.team));

  // 6) 2D 后端。本移植只有 OpenCV 一条路径，后端不可用时连通域恒为空 —
  //    表现为"感知一直没反应"，而性能门禁反而会"通过"。所以必须在这里显式挡住。
  {
    const std::vector<double> roi_normalized(
      config.cameras.roi_normalized.begin(), config.cameras.roi_normalized.end());
    const core::ImagePreprocessor preprocessor(
      pipeline.color(), roi_normalized, config.cameras.min_component_pixels);
    const std::string backend = preprocessor.backend();
    check(
      backend == "cv2",
      "2D 后端 = " + backend + "（期望 cv2；不可用时每帧都拿不到候选件）");
  }

  std::cout << "\n";
  if (!failures.empty()) {
    std::cout << "自检未通过：" << failures.size() << " 项失败\n";
    return 1;
  }
  std::cout << "自检全部通过\n";
  return 0;
}

int cli_run(const std::vector<std::string> & arguments)
{
  bool show_demo = false;
  bool show_budget = false;
  bool show_rules = false;
  bool show_selftest = false;
  bool show_profile = false;
  std::optional<std::string> config_path = std::nullopt;

  for (std::size_t index = 0; index < arguments.size(); ++index) {
    const std::string & argument = arguments[index];
    if (argument == "-h" || argument == "--help") {
      std::cout << help_text();
      return 0;
    }
    if (argument == "--demo") {
      show_demo = true;
      continue;
    }
    if (argument == "--budget") {
      show_budget = true;
      continue;
    }
    if (argument == "--rules") {
      show_rules = true;
      continue;
    }
    if (argument == "--selftest") {
      show_selftest = true;
      continue;
    }
    if (argument == "--profile") {
      show_profile = true;
      continue;
    }
    if (argument == "--config") {
      if (index + 1U >= arguments.size()) {
        std::cerr << "argument --config: expected one argument\n" << kUsage;
        return 2;
      }
      config_path = arguments[++index];
      continue;
    }
    std::cerr << "unrecognized arguments: " << argument << "\n" << kUsage;
    return 2;
  }

  // 优先级与 Python 版一致：demo > budget > rules > profile > selftest > help。
  try {
    if (show_demo) {
      const DemoReport report = config_path.has_value() ?
        build_demo(common::config::VisionConfig::from_yaml(config_path, common::TeamColor::RED)) :
        build_demo(common::TeamColor::RED);
      std::cout << report.text;
      std::cout.flush();
      return 0;
    }

    if (show_budget) {
      const common::config::VisionConfig config =
        common::config::VisionConfig::from_yaml(config_path, common::TeamColor::RED);
      const core::BudgetPlanner planner(config.budget);
      std::cout << planner.report();
      std::cout.flush();
      return 0;
    }

    if (show_rules) {
      // 规则映射是对照表，重定向到文件时要能 grep，所以关掉颜色。
      const common::terminal::TerminalDashboard dashboard(false);
      std::cout << dashboard.banner() << "\n\n" << dashboard.rules_summary() << "\n";
      std::cout.flush();
      return 0;
    }

    if (show_profile) {
      const BudgetVerdict verdict = profile_pipeline(config_path, 15);
      std::cout << verdict.report();
      std::cout.flush();
      return verdict.ok() ? 0 : 1;
    }

    if (show_selftest) {
      return run_selftest(config_path);
    }
  } catch (const std::exception & error) {
    std::cerr << "执行失败: " << error.what() << "\n";
    return 1;
  }

  std::cout << help_text();
  return 0;
}

int cli_main(int argc, char ** argv)
{
  std::vector<std::string> arguments;
  arguments.reserve(static_cast<std::size_t>(argc > 0 ? argc - 1 : 0));
  for (int index = 1; index < argc; ++index) {
    arguments.emplace_back(argv[index] == nullptr ? "" : argv[index]);
  }
  return cli_run(arguments);
}
}  // namespace nvwa::devtools

#if defined(MEIC_VISION_DEVTOOLS_WITH_MAIN_CLI)
int main(int argc, char ** argv) { return nvwa::devtools::cli_main(argc, argv); }
#endif

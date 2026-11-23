// 离线演示的实现：合成点云 -> 六个算子 -> 视角规划 -> 保护法则 -> 一帧快照。
//
// 全部数据由规则表推导（rules::FOUNDATION / TOP / TOWER / FIELD），本文件不出现
// 350/200/0.9 这类字面量：规则一改，演示与判据同步变化，不会出现"演示算的是旧尺寸"。
#include "nvwa_devtools/demo.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/terminal.hpp"
#include "nvwa_br_perception_core/view.hpp"

namespace nvwa::devtools
{
namespace
{
std::size_t codepoint_length(const std::string & text)
{
  std::size_t count = 0;
  for (unsigned char byte : text) {
    if ((byte & 0xC0U) != 0x80U) {
      ++count;
    }
  }
  return count;
}

std::string pad_right(const std::string & text, std::size_t width)
{
  const std::size_t length = codepoint_length(text);
  if (length >= width) {
    return text;
  }
  return text + std::string(width - length, ' ');
}

int sample_count(double edge, double step)
{
  if (step <= 0.0) {
    return 2;
  }
  return std::max(2, static_cast<int>(std::llround(edge / step)));
}

std::vector<double> offsets_of(double edge, int count)
{
  std::vector<double> offsets;
  offsets.reserve(static_cast<std::size_t>(count) + 1);
  const double half = edge / 2.0;
  for (int index = 0; index <= count; ++index) {
    offsets.push_back(-half + static_cast<double>(index) * (edge / static_cast<double>(count)));
  }
  return offsets;
}

bool has_face(const std::vector<std::string> & faces, const char * name)
{
  return std::find(faces.begin(), faces.end(), name) != faces.end();
}

std::string boolean_text(bool value)
{
  // 与 Python 版 f"...{satisfied}..." 的输出逐字对齐（True / False）。
  return value ? "True" : "False";
}

std::string number_text(double value, int precision)
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", precision, value);
  return std::string(buffer);
}
}  // namespace

// ---------------------------------------------------------------------------
// 合成点云
// ---------------------------------------------------------------------------
std::vector<common::Vec3> cube_surface(const common::Vec3 & center, double edge, double step)
{
  const double half = edge / 2.0;
  const int count = sample_count(edge, step);
  const std::vector<double> offsets = offsets_of(edge, count);
  std::vector<common::Vec3> points;
  points.reserve(offsets.size() * offsets.size() * 6U);
  for (double u : offsets) {
    for (double v : offsets) {
      points.emplace_back(center.x - half, center.y + u, center.z + v);  // -X 面
      points.emplace_back(center.x + half, center.y + u, center.z + v);  // +X 面
      points.emplace_back(center.x + u, center.y - half, center.z + v);  // -Y 面
      points.emplace_back(center.x + u, center.y + half, center.z + v);  // +Y 面
      points.emplace_back(center.x + u, center.y + v, center.z - half);  // -Z 面
      points.emplace_back(center.x + u, center.y + v, center.z + half);  // +Z 面
    }
  }
  return points;
}

std::vector<common::Vec3> visible_surfaces(
  const common::Vec3 & center, double edge, const std::vector<std::string> & faces, double step)
{
  const double half = edge / 2.0;
  const int count = sample_count(edge, step);
  const std::vector<double> offsets = offsets_of(edge, count);
  const bool plus_z = has_face(faces, "+Z");
  const bool plus_x = has_face(faces, "+X");
  const bool plus_y = has_face(faces, "+Y");
  std::vector<common::Vec3> points;
  points.reserve(offsets.size() * offsets.size() * 3U);
  for (double u : offsets) {
    for (double v : offsets) {
      if (plus_z) {
        points.emplace_back(center.x + u, center.y + v, center.z + half);
      }
      if (plus_x) {
        points.emplace_back(center.x + half, center.y + u, center.z + v);
      }
      if (plus_y) {
        points.emplace_back(center.x + u, center.y + half, center.z + v);
      }
    }
  }
  return points;
}

std::vector<common::Vec3> stacked_tower_points(const common::Vec3 & base, double base_z)
{
  std::vector<common::Vec3> points;
  for (int index = 0; index < 3; ++index) {
    const double center_z = base_z + common::rules::TOWER.center_z(index);
    const auto layer = cube_surface(
      common::Vec3(base.x, base.y, center_z), common::rules::TOWER.layer_edges_m[static_cast<std::size_t>(index)]);
    points.insert(points.end(), layer.begin(), layer.end());
  }
  return points;
}

core::ColorProbe mixed_top_color_probe()
{
  const common::color::Rgb red{223, 34, 34};
  const common::color::Rgb blue{50, 0, 255};
  return [red, blue](const common::Vec3 & normal, const common::Vec3 &) {
    std::vector<common::color::Rgb> pixels;
    pixels.reserve(60);
    if (std::fabs(normal.z) > 0.7) {
      // 朝上/朝下的面：半红半蓝（术语 13 + 4.1.4 的开赛状态）。
      pixels.insert(pixels.end(), 30, red);
      pixels.insert(pixels.end(), 30, blue);
      return pixels;
    }
    if (normal.x > 0.7) {
      pixels.insert(pixels.end(), 60, red);   // +X：纯红
      return pixels;
    }
    if (normal.x < -0.7) {
      pixels.insert(pixels.end(), 60, blue);  // -X：纯蓝
      return pixels;
    }
    // ±Y：半红半蓝（4 个侧面都一样）。
    pixels.insert(pixels.end(), 30, red);
    pixels.insert(pixels.end(), 30, blue);
    return pixels;
  };
}

common::Pose3 pose_at(double x, double y, double yaw)
{
  return common::Pose3(common::Vec3(x, y, 0.0), 0.0, 0.0, yaw, "odom");
}

// ---------------------------------------------------------------------------
// 演示主体
// ---------------------------------------------------------------------------
DemoReport build_demo(const common::config::VisionConfig & config, common::TeamColor team)
{
  namespace rules = common::rules;

  DemoReport report;
  core::VisionPipeline pipeline(config, team);
  const common::terminal::TerminalDashboard dashboard(true);

  // banner() / rules_summary() / snapshot() 都不带结尾换行（它们是可拼接的文本块），
  // 这里按 Python 版 print() 的语义补上换行与空行，输出才能逐行对照。
  std::string text;
  text += dashboard.banner();
  text += "\n";
  text += dashboard.rules_summary();
  text += "\n\n";

  // --- I1：先把"机器人已经静止"这件事建立起来 ---
  // 静止时长由视觉自己从底盘位姿算出（StationarityMonitor），不接受自报。
  pipeline.update_base_pose(pose_at(0.0, 0.0, 0.0), 0.0);
  const double now = 0.60;  // 0.6 s > static_before_measurement_s(0.30) -> I1 满足

  // --- 传递区：一件 350（红） + 一件 200（朝上半红半蓝） ---
  const common::Vec3 heavy_center(
    0.90, -0.26, rules::FOUNDATION.max_edge_m() / 2.0);
  const common::Vec3 top_center(0.90, 0.28, rules::TOP.max_edge_m() / 2.0);

  std::vector<core::PieceCandidate> candidates;
  {
    core::PieceCandidate candidate;
    candidate.slot_id = "transfer_01";
    candidate.points = cube_surface(heavy_center, rules::FOUNDATION.max_edge_m());
    candidate.color = common::TeamColor::RED;
    candidate.view_angle_deg = 38.0;
    candidate.top_pixels = 4200;
    candidate.stamp_s = now;
    candidate.image_bbox = std::array<int, 4>{{240, 300, 400, 460}};
    candidates.push_back(std::move(candidate));
  }
  {
    core::PieceCandidate candidate;
    candidate.slot_id = "transfer_02";
    candidate.points = visible_surfaces(top_center, rules::TOP.max_edge_m());
    // 2D 阶段只看红像素，会先判成"红"；O_top 之后才判出朝上是 MIXED。
    candidate.color = common::TeamColor::RED;
    candidate.view_angle_deg = 35.0;
    candidate.top_pixels = 1500;
    candidate.stamp_s = now;
    candidate.image_bbox = std::array<int, 4>{{430, 300, 520, 390}};
    candidate.color_probe = mixed_top_color_probe();
    candidates.push_back(std::move(candidate));
  }

  auto observed = pipeline.observe_transfer(candidates, now);
  report.pieces = observed.first;
  report.transfer_results = observed.second;

  text += "【传递区】候选 " + std::to_string(candidates.size()) + " 件，产出稳定事实 " +
    std::to_string(report.pieces.size()) + " 件\n";
  for (const auto & result : report.transfer_results) {
    text += "  " + pad_right(result.operator_name, 12U) + pad_right(common::to_string(result.truth), 8U) +
      "conf=" + number_text(result.confidence(), 2);
    if (result.reason.has_value()) {
      text += " 理由=" + result.reason->to_string();
    }
    text += "\n";
  }
  text += "\n";

  // --- 建塔处：三层完整塔 ---
  const std::string tower_id = "l1_public_1";
  const double tower_base = rules::FIELD.l1_build_floor_z_m();
  const std::vector<common::Vec3> tower_points = stacked_tower_points(common::Vec3(1.30, 0.35, 0.0), tower_base);
  // 顶层顶面颜色本应由腕部 O_top 给出（头部相机看不到 1.5 m 高的塔顶），这里直接给结果。
  report.tower_result = pipeline.observe_tower(
    tower_id, tower_points, std::optional<double>(30.0), now, common::UpFace::PURE_RED);
  {
    const core::OperatorPayload & payload = report.tower_result.payload;
    const double height = payload.height_m.value_or(0.0);
    const double top_edge = payload.top_edge_m.value_or(0.0);
    const double verticality = payload.verticality_deg.value_or(0.0);
    text += "【建塔处 " + tower_id + "】" + common::to_string(report.tower_result.truth) + "  h=" +
      number_text(height, 3) + "m  顶层宽=" + number_text(top_edge, 3) + "m  垂直度=" +
      number_text(verticality, 2) + "°";
    if (!payload.verticality_valid) {
      text += " (单层，不可测)";
    }
    text += "\n\n";
  }

  // --- C：视角规划器 ---
  const double tower_top_z = rules::FIELD.l1_build_floor_z_m() + rules::TOWER.total_height_m();
  {
    // 视角域必须与**算子配置**同源：直接 set_domains(default_domains()) 会把
    // vision.yaml 里的 min_view_angle_deg（塔顶 15°）覆盖回默认值（25°），
    // 于是"腕部举到 1.60 m 看塔顶"被判不可行 —— 演示结论会与方案书相反。
    core::ViewPlanner planner(config.view, config.operators);
    std::map<std::string, double> camera_heights{
      {"head", config.head_to_base.translation.z}, {"wrist", 1.30}};
    planner.set_camera_heights(camera_heights);
    planner.set_intrinsics_fx(config.cameras.head.intrinsics.fx);

    const std::vector<core::CylinderObstacle> obstacles{
      core::CylinderObstacle::for_tower(common::Vec3(1.9, -0.4, 0.0), 0.6, 0.9, "已建塔")};

    text += "【视角规划器】L1 三层塔顶面 z=" + number_text(tower_top_z, 2) + " m（头部相机 " +
      number_text(config.head_to_base.translation.z, 2) + " m -> 在目标下方）\n";

    // 三个算子看的是**不同高度的同一个目标**：塔顶面 1.50 m、座孔 1.70 m。
    // 这正好演示"目标高于相机时必须举臂"这条几何事实。
    struct Question {
      const char * operator_name;
      const char * label;
      double target_z;
      std::vector<core::ViewGoal> * goals;
    };
    const std::vector<Question> questions{
      {"top", "塔顶六面分类", tower_top_z, &report.top_goals},
      {"slot", "塔轮廓", tower_top_z, &report.slot_goals},
      {"hole", "中央基座座孔", rules::FIELD.central_base_rim_z_m(), &report.hole_goals},
    };
    for (const Question & question : questions) {
      const common::Vec3 target(1.30, 0.35, question.target_z);
      *question.goals = planner.plan(question.operator_name, target, std::nullopt, obstacles);
      const std::string label = pad_right(question.label, 14U);
      if (question.goals->empty()) {
        if (std::string(question.operator_name) == "hole") {
          report.hole_diagnosis = planner.diagnose(question.operator_name, target, obstacles);
        }
        text += "  " + label + "无可行视角（需先移动/改变举升高度）\n";
        continue;
      }
      const core::ViewGoal & best = question.goals->front();
      text += "  " + label + "用【" + best.camera + "】@z=" + number_text(best.camera_height_m, 2) +
        "m 距 " + number_text(best.distance_m, 2) + " m 方位 " + number_text(best.azimuth_deg, 0) +
        "° γ=" + number_text(best.gamma_deg, 1) + "° 期望 " + std::to_string(best.expected_pixels) +
        " px² " + best.notes + "\n";
    }
    text += "\n";
  }

  // --- 保护法则（3.6.1）的视觉侧判定 ---
  {
    const auto protection = pipeline.protected_towers(now);
    report.protection_satisfied = std::get<0>(protection);
    report.own_towers = std::get<1>(protection);
    report.public_towers = std::get<2>(protection);
    text += "【保护法则 3.6.1】满足=" + boolean_text(report.protection_satisfied) + "  本队全塔=" +
      std::to_string(report.own_towers) + " 座  其中公共建塔处=" + std::to_string(report.public_towers) +
      " 座（要求 ≥" + std::to_string(rules::PROTECTION.towers_required) + " 且公共 ≥" +
      std::to_string(rules::PROTECTION.public_required) + "）\n\n";
  }

  // --- 一帧完整快照（世界状态表 + 事件） ---
  report.snapshot = pipeline.snapshot(now);
  text += dashboard.snapshot(report.snapshot);
  text += "\n\n";

  // 收尾说明必须保留：本包只发事实，动作由行为树决定。删掉这句之后，
  // 读输出的人很容易把"需翻转->RED"当成"视觉在指挥翻转"。
  text += std::string(common::terminal::Palette::BOLD) + "说明" + common::terminal::Palette::RESET +
    "：以上全部是**事实**。本包不选目标、不排顺序、不发动作命令 —— 那是行为树的职责。\n";

  report.text = std::move(text);
  return report;
}

DemoReport build_demo(common::TeamColor team)
{
  const common::config::VisionConfig config = common::config::VisionConfig::from_yaml(std::nullopt, team);
  return build_demo(config, team);
}

int run_demo()
{
  const DemoReport report = build_demo(common::TeamColor::RED);
  std::cout << report.text;
  std::cout.flush();
  return 0;
}

int demo_main(int argc, char ** argv)
{
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index] == nullptr ? "" : argv[index];
    if (argument == "--help" || argument == "-h") {
      std::cout << "用法: meic_vision_demo\n\n"
                   "离线跑通整条事实链（合成点云，不需要 ROS / 相机）。\n"
                   "不带任何参数；要看每阶段耗时请用 meic_vision_profile。\n";
      return 0;
    }
    std::cerr << "未知参数: " << argument << "（meic_vision_demo 不接受参数）\n";
    return 2;
  }
  try {
    return run_demo();
  } catch (const std::exception & error) {
    // 演示是离线工具：配置缺失要把原因打出来，而不是抛穿到 main 之外变成 abort。
    std::cerr << "演示失败: " << error.what() << "\n";
    return 1;
  }
}
}  // namespace nvwa::devtools

#if defined(MEIC_VISION_DEVTOOLS_WITH_MAIN_DEMO)
int main(int argc, char ** argv) { return nvwa::devtools::demo_main(argc, argv); }
#endif

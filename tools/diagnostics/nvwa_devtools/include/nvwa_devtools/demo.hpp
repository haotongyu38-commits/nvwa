// 离线演示：不接机器人、不接 ROS，用合成点云跑通整条事实链。
//
// 它证明的是"整条链能跑、判据能给出结论"，**不是**"精度达标"。所有合成数据都按规则尺寸
// （350 / 200 / 500 / 900）构造，因此可以同时当作**几何一致性的回归测试**：
//
// * 350 件 -> O_box 给出顶面中心、偏航、尺寸、层号；
// * 200 件（朝上半红半蓝、+X 侧纯红）-> O_top 给出"需翻转->RED"以及**可直接执行的旋转轴**；
// * 三层塔（350+350+200，底 0.6 m）-> O_slot 判 COMPLETE、顶层宽 0.20、垂直度可测；
// * 视角规划器 -> 演示"L1 塔顶 1.5 m 高于头部相机 1.28 m，头部不可行、只能腕部"。
//
// 为什么把"构造"与"打印"拆成 build_demo() / run_demo()
// ---------------------------------------------------
// 单测要断言的是**结论**（COMPLETE、MIXED、flip.angle_deg=90、保护法则不满足），
// 而不是从一段打印文本里抠数字。文本解析出来的断言会在改了措辞之后静默失效，
// 结构化的 DemoReport 让"演示脚本的结论"变成可编译、可断言的契约。
#pragma once

#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/operators.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_br_perception_core/view.hpp"

namespace nvwa::devtools
{
namespace common = nvwa::facts;
namespace core = nvwa::perception;

// ---------------------------------------------------------------------------
// 合成点云
// ---------------------------------------------------------------------------
std::vector<common::Vec3> cube_surface(const common::Vec3 & center, double edge, double step = 0.030);

std::vector<common::Vec3> visible_surfaces(
  const common::Vec3 & center, double edge,
  const std::vector<std::string> & faces = {"+Z", "+X", "+Y"}, double step = 0.030);

std::vector<common::Vec3> stacked_tower_points(const common::Vec3 & base, double base_z);

core::ColorProbe mixed_top_color_probe();

common::Pose3 pose_at(double x, double y, double yaw = 0.0);

// ---------------------------------------------------------------------------
// 演示结论（结构化）
// ---------------------------------------------------------------------------
struct DemoReport {
  std::vector<core::OperatorResult> transfer_results;
  std::vector<common::PieceObservation> pieces;
  core::OperatorResult tower_result;
  std::vector<core::ViewGoal> top_goals;
  std::vector<core::ViewGoal> slot_goals;
  std::vector<core::ViewGoal> hole_goals;
  std::string hole_diagnosis;
  bool protection_satisfied = false;
  int own_towers = 0;
  int public_towers = 0;
  common::PerceptionSnapshot snapshot;
  std::string text;
};

DemoReport build_demo(
  const common::config::VisionConfig & config, common::TeamColor team = common::TeamColor::RED);

DemoReport build_demo(common::TeamColor team = common::TeamColor::RED);

int run_demo();

int demo_main(int argc, char ** argv);
}  // namespace nvwa::devtools

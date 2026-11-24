// 测试共用的合成几何与构造工具（**只给单测用**）。
//
// 集中在这里，是为了让**测试数据只有一份来源**：所有尺寸都从 rules.hpp 取，
// 不在测试里重写 350 / 200 / 0.09 这些常数。否则规则一改，测试和实现会各错一半。
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/color.hpp"
#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/operators.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"

namespace nvwa::perception
{
namespace test_support
{
inline const common::color::Rgb RED_PIXEL{223, 34, 34};
inline const common::color::Rgb BLUE_PIXEL{50, 0, 255};
inline const common::color::Rgb BACKGROUND_PIXEL{30, 70, 30};

std::vector<common::Vec3> cube_points(
  const common::Vec3 & center, double edge, double step = 0.030);

std::vector<common::Vec3> cube_visible_surfaces(
  const common::Vec3 & center, double edge,
  const std::vector<std::string> & visible = {"+Z", "+X", "+Y"}, double step = 0.030);

std::vector<common::Vec3> circle_points(
  const common::Vec3 & center, double radius, int count = 48);

std::vector<common::Vec3> sphere_points(
  const common::Vec3 & center, double radius, int rings = 5, int sectors = 16);

std::vector<common::Vec3> stacked_tower_points(
  double x = 1.2, double y = 0.3, std::optional<double> base_z = std::nullopt, int layers = 3,
  const std::vector<double> & x_offsets = {});

ColorProbe face_probe(bool up_mixed = true, common::TeamColor plus_x = common::TeamColor::RED);

common::config::VisionConfig make_config(common::TeamColor team = common::TeamColor::RED);

VisionPipeline make_pipeline(common::TeamColor team = common::TeamColor::RED);

double make_stationary(VisionPipeline & pipeline, double still_seconds = 0.60);

common::Pose3 base_pose(double x, double y, double yaw);
}  // namespace test_support
}  // namespace nvwa::perception

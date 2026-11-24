#include "test_support.hpp"

#include <algorithm>
#include <cmath>

#include "nvwa_facts/rules.hpp"

namespace nvwa::perception
{
namespace test_support
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

bool contains(const std::vector<std::string> & values, const std::string & value)
{
  return std::find(values.begin(), values.end(), value) != values.end();
}
}  // namespace

std::vector<common::Vec3> cube_points(
  const common::Vec3 & center, double edge, double step)
{
  const double half = edge / 2.0;
  const int count = std::max(2, static_cast<int>(std::lround(edge / step)));
  const double increment = edge / static_cast<double>(count);
  std::vector<common::Vec3> points;
  points.reserve(static_cast<std::size_t>(6) * static_cast<std::size_t>(count + 1) *
                 static_cast<std::size_t>(count + 1));
  for (int u_index = 0; u_index <= count; ++u_index) {
    const double u = -half + static_cast<double>(u_index) * increment;
    for (int v_index = 0; v_index <= count; ++v_index) {
      const double v = -half + static_cast<double>(v_index) * increment;
      points.push_back(common::Vec3{center.x - half, center.y + u, center.z + v});
      points.push_back(common::Vec3{center.x + half, center.y + u, center.z + v});
      points.push_back(common::Vec3{center.x + u, center.y - half, center.z + v});
      points.push_back(common::Vec3{center.x + u, center.y + half, center.z + v});
      points.push_back(common::Vec3{center.x + u, center.y + v, center.z - half});
      points.push_back(common::Vec3{center.x + u, center.y + v, center.z + half});
    }
  }
  return points;
}

std::vector<common::Vec3> cube_visible_surfaces(
  const common::Vec3 & center, double edge, const std::vector<std::string> & visible, double step)
{
  const double half = edge / 2.0;
  const int count = std::max(2, static_cast<int>(std::lround(edge / step)));
  const double increment = edge / static_cast<double>(count);
  std::vector<common::Vec3> points;
  for (int u_index = 0; u_index <= count; ++u_index) {
    const double u = -half + static_cast<double>(u_index) * increment;
    for (int v_index = 0; v_index <= count; ++v_index) {
      const double v = -half + static_cast<double>(v_index) * increment;
      if (contains(visible, "+Z")) {
        points.push_back(common::Vec3{center.x + u, center.y + v, center.z + half});
      }
      if (contains(visible, "-Z")) {
        points.push_back(common::Vec3{center.x + u, center.y + v, center.z - half});
      }
      if (contains(visible, "+X")) {
        points.push_back(common::Vec3{center.x + half, center.y + u, center.z + v});
      }
      if (contains(visible, "-X")) {
        points.push_back(common::Vec3{center.x - half, center.y + u, center.z + v});
      }
      if (contains(visible, "+Y")) {
        points.push_back(common::Vec3{center.x + u, center.y + half, center.z + v});
      }
      if (contains(visible, "-Y")) {
        points.push_back(common::Vec3{center.x + u, center.y - half, center.z + v});
      }
    }
  }
  return points;
}

std::vector<common::Vec3> circle_points(
  const common::Vec3 & center, double radius, int count)
{
  std::vector<common::Vec3> points;
  points.reserve(static_cast<std::size_t>(count));
  for (int index = 0; index < count; ++index) {
    const double angle = 2.0 * kPi * static_cast<double>(index) / static_cast<double>(count);
    points.push_back(common::Vec3{
      center.x + radius * std::cos(angle), center.y + radius * std::sin(angle), center.z});
  }
  return points;
}

std::vector<common::Vec3> sphere_points(
  const common::Vec3 & center, double radius, int rings, int sectors)
{
  std::vector<common::Vec3> points;
  points.reserve(static_cast<std::size_t>(rings) * static_cast<std::size_t>(sectors));
  for (int ring = 1; ring <= rings; ++ring) {
    const double phi = kPi * static_cast<double>(ring) / static_cast<double>(rings + 1);
    for (int sector = 0; sector < sectors; ++sector) {
      const double theta = 2.0 * kPi * static_cast<double>(sector) / static_cast<double>(sectors);
      points.push_back(common::Vec3{
        center.x + radius * std::sin(phi) * std::cos(theta),
        center.y + radius * std::sin(phi) * std::sin(theta),
        center.z + radius * std::cos(phi)});
    }
  }
  return points;
}

std::vector<common::Vec3> stacked_tower_points(
  double x, double y, std::optional<double> base_z, int layers,
  const std::vector<double> & x_offsets)
{
  const common::rules::TowerSpec & spec = common::rules::TOWER;
  const double base = base_z.has_value() ? *base_z : common::rules::FIELD.l1_build_floor_z_m();
  std::vector<common::Vec3> points;
  for (int index = 0; index < layers; ++index) {
    const double offset =
      static_cast<std::size_t>(index) < x_offsets.size() ? x_offsets[static_cast<std::size_t>(index)]
                                                         : 0.0;
    const common::Vec3 center{
      x + offset, y, base + spec.center_z(index)};
    const std::vector<common::Vec3> cube =
      cube_points(center, spec.layer_edges_m[static_cast<std::size_t>(index)]);
    points.insert(points.end(), cube.begin(), cube.end());
  }
  return points;
}

ColorProbe face_probe(bool up_mixed, common::TeamColor plus_x)
{
  std::vector<common::color::Rgb> mixed;
  mixed.reserve(60);
  for (int index = 0; index < 30; ++index) {
    mixed.push_back(RED_PIXEL);
  }
  for (int index = 0; index < 30; ++index) {
    mixed.push_back(BLUE_PIXEL);
  }
  const std::vector<common::color::Rgb> pure_red(60, RED_PIXEL);
  const std::vector<common::color::Rgb> pure_blue(60, BLUE_PIXEL);

  return [up_mixed, plus_x, mixed, pure_red, pure_blue](
           const common::Vec3 & normal, const common::Vec3 & /*centroid*/) {
    if (std::fabs(normal.z) > 0.7) {
      if (up_mixed) {
        return mixed;
      }
      return normal.z > 0.0 ? pure_red : pure_blue;
    }
    if (normal.x > 0.7) {
      return plus_x == common::TeamColor::RED ? pure_red : pure_blue;
    }
    if (normal.x < -0.7) {
      return plus_x == common::TeamColor::RED ? pure_blue : pure_red;
    }
    return mixed;
  };
}

common::config::VisionConfig make_config(common::TeamColor team)
{
  return common::config::VisionConfig::from_yaml(std::nullopt, team);
}

VisionPipeline make_pipeline(common::TeamColor team)
{
  return VisionPipeline(make_config(team), team);
}

double make_stationary(VisionPipeline & pipeline, double still_seconds)
{
  pipeline.update_base_pose(base_pose(0.0, 0.0, 0.0), 0.0);
  return still_seconds;
}

common::Pose3 base_pose(double x, double y, double yaw)
{
  return common::Pose3{common::Vec3{x, y, 0.0}, 0.0, 0.0, yaw, "odom"};
}
}  // namespace test_support
}  // namespace nvwa::perception

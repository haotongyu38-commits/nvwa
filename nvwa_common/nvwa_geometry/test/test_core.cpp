// 几何基元 + 足迹/球面拟合：**纯几何**，不含塔/任务语义（那些在各自包里）。
#include <nvwa_geometry/geometry.hpp>
#include <nvwa_geometry/placement.hpp>
#include <nvwa_geometry/ball.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>
int main() {
  auto corners = nvwa::geometry::cuboidCorners(.35);
  assert(std::abs(corners[4].z() - .35) < 1e-12);
  std::array<nvwa::geometry::Plane, 3> planes{
    nvwa::geometry::Plane(1, 0, 0, -1), nvwa::geometry::Plane(0, 1, 0, -2),
    nvwa::geometry::Plane(0, 0, 1, -3)};
  auto p = nvwa::geometry::intersectThreePlanes(planes);
  assert(p && (p.value() - Eigen::Vector3d(1, 2, 3)).norm() < 1e-9);

  std::vector<Eigen::Vector2d> green{{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  std::vector<Eigen::Vector2d> pts{{.5, .5}, {.6, .6}};
  assert(nvwa::geometry::convexRegionContains(green, pts, .1));
  std::cout << "geometry primitives + footprint tests passed\n";
  return 0;
}

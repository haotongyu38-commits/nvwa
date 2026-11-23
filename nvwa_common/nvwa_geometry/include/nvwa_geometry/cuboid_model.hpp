// 立方体/塔块几何模型。
//
// 8 个角点的编号与物体系**逐字沿用 R8 的 `docs/keypoint_pose_spec.md`**，
// 因为标注、数据集、训练标签全部依赖这套编号；改它会静默破坏已有的 68k 数据集。
//
//   原点：底面几何中心      +X：物体自身"右"
//   +Y：物体自身"前"        +Z：朝上（与重力反向）
//
//   kpt 0 (-s/2,-s/2,0)   1 (+s/2,-s/2,0)   2 (+s/2,+s/2,0)   3 (-s/2,+s/2,0)   底面
//   kpt 4 (-s/2,-s/2,s)   5 (+s/2,-s/2,s)   6 (+s/2,+s/2,s)   7 (-s/2,+s/2,s)   顶面
//
// 0→1→2→3 俯视逆时针；4..7 与 0..3 的 xy 一一对应（4 在 0 正上方）。
#pragma once

#include <array>
#include <cmath>
#include <utility>

#include "nvwa_geometry/camera_model.hpp"

namespace nvwa::geometry
{

inline constexpr int kNumCorners = 8;
inline constexpr int kNumFaces = 6;
inline constexpr int kNumEdges = 12;

// 面的编号约定：0=-Z(底) 1=+Z(顶) 2=-Y 3=+Y 4=-X 5=+X
enum class CuboidFace : int {
  kNegZ = 0,
  kPosZ = 1,
  kNegY = 2,
  kPosY = 3,
  kNegX = 4,
  kPosX = 5,
};

struct CuboidSpec {
  double side_x = 0.350;
  double side_y = 0.350;
  double side_z = 0.350;

  double max_side() const { return std::max({side_x, side_y, side_z}); }
  double min_side() const { return std::min({side_x, side_y, side_z}); }
  double volume() const { return side_x * side_y * side_z; }

  // V3 规则常量：中段/塔基方块 350 mm，塔顶 200 mm（数值来自 field 配置，这里只给默认值）。
  static CuboidSpec block350() { return CuboidSpec{0.350, 0.350, 0.350}; }
  static CuboidSpec top200() { return CuboidSpec{0.200, 0.200, 0.200}; }
  static CuboidSpec from_side(double side) { return CuboidSpec{side, side, side}; }
};

// 物体系 8 角点，顺序与 R8 keypoint spec 一致。
std::array<Vec3, kNumCorners> cuboid_object_corners(const CuboidSpec & spec);

// 某个角点相邻的三个面。
std::array<int, 3> cuboid_corner_faces(int corner);

// 某个面的四个角点（俯视逆时针，从 +Z 方向看；底面从 -Z 方向看）。
std::array<int, 4> cuboid_face_corners(int face);

Vec3 cuboid_face_normal(int face);

// 12 条棱（端点角点编号）。
std::array<std::pair<int, int>, kNumEdges> cuboid_edges();

// 相邻角点对（共 12 条棱）——可见性推理与"棱角配准"都要用。
bool cuboid_corners_adjacent(int a, int b);

// 点是否在块内（margin 允许贴面误差）。
bool cuboid_contains(const CuboidSpec & spec, const Vec3 & point_object, double margin = 0.005);

// 到表面的最短距离（米）。用于点云到模型的距离残差。
double cuboid_distance_to_surface(const CuboidSpec & spec, const Vec3 & point_object);

// 俯视 yaw 的等价类：纯色方块绕竖直轴 90° 对称，yaw 只有 mod 90° 的意义。
// 返回 4 个等价代表元（弧度，按升序）。
std::array<double, 4> yaw_equivalents_rad(double yaw_rad);

double normalize_angle_rad(double angle_rad);

// 从等价集里挑一个离参考值最近的（下游对齐要用它，而不是裸的 yaw）。
double closest_yaw_equivalent(double yaw_rad, double reference_rad);

}  // namespace nvwa::geometry

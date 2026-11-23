// 单层方块的棱线 / 三维重建（M2）。
//
// 目标：把"方块在哪、朝哪"从"整团点云质心"升级成"三维棱线与平面配准"。
//
// 三条方法论边界（对应重构清单 §3.2 B/C/D）
// -------------------------------------------------
// 1. **2D 棱线只负责候选与关联，不单独判毫米级对齐**。先颜色/几何 ROI 圈出方块区域，
//    再用 Canny + LSD 提取棱线候选，筛掉背景棱线，记录端点/角度/像素长/置信度。
// 2. **3D 棱线由两侧平面交线恢复**：2D 棱线两侧各拟合 3D 平面，取交线。只有单面 / 深度
//    缺失 / 两侧平面近平行时，该自由度显式标为不可观测（observable=false），**不猜**。
// 3. **正方形 90° 旋转对称**：yaw 归一到 (-45°, 45°]，避免 0/90° 间跳变；且不用被遮挡
//    后的点云质心当几何中心 —— 中心由顶面**最小面积矩形的中心** + 已知尺寸反推（M9）。
// 4. **棱线有身份**：每条恢复出的 3D 棱线都要关联到 OBB 的固定编号（0–11），
//    否则"上下层对应棱线"无从谈起（M9）。关联不上就留 -1，宁缺勿错。
//
// 本模块是纯函数（几何 + OpenCV），不含 ROS、不含相机，可在无 ROS 环境单测。
#pragma once

#include <array>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

using CuboidOperatorConfig = common::config::CuboidOperatorConfig;

// ---------------------------------------------------------------------------
// 2D 棱线候选
// ---------------------------------------------------------------------------
struct Edge2D {
  double u0 = 0.0;
  double v0 = 0.0;
  double u1 = 0.0;
  double v1 = 0.0;
  double length_px = 0.0;
  double angle_deg = 0.0;
  double confidence = 0.0;
};

std::vector<Edge2D> extract_edges_2d(
  const cv::Mat & gray, const std::array<int, 4> & roi, const CuboidOperatorConfig & config);

// ---------------------------------------------------------------------------
// 3D 棱线恢复
// ---------------------------------------------------------------------------
using DepthSampler = std::function<std::optional<common::Vec3>(double u, double v)>;

std::optional<common::CuboidEdge3D> recover_edge_3d(
  const Edge2D & edge, const DepthSampler & sampler, const CuboidOperatorConfig & config);

// ---------------------------------------------------------------------------
// OBB 棱线编号（M9）
// ---------------------------------------------------------------------------
struct ObbEdgeIndex {
  common::Vec3 local_start;
  common::Vec3 local_end;
  int direction_axis = 0;
};

ObbEdgeIndex obb_edge(int index, const common::Dimensions & dimensions);

common::Vec3 obb_local_to_base(
  const common::Vec3 & local, const common::Pose3 & pose);

int obb_edges_touching_faces(const std::vector<std::string> & visible_faces);

// ---------------------------------------------------------------------------
// 单层方块位姿
// ---------------------------------------------------------------------------
common::ObservedCuboid fit_cuboid(
  const std::vector<common::Vec3> & top_points, const std::vector<Edge2D> & edges,
  const DepthSampler & sampler, common::PieceKind kind, const CuboidOperatorConfig & config,
  double stamp_s = 0.0, const std::string & cuboid_id = "");

bool assign_edge_to_obb(
  common::CuboidEdge3D & edge, const common::Pose3 & pose, const common::Dimensions & dimensions,
  const CuboidOperatorConfig & config);

common::ObservedCuboid fit_cuboid_from_visible_faces(
  const std::vector<common::Vec3> & face_points, common::PieceKind kind,
  const CuboidOperatorConfig & config, double stamp_s = 0.0,
  const std::string & cuboid_id = "", const std::string & tower_slot = "",
  int layer_index = -1);

// ---------------------------------------------------------------------------
// 3D -> 2D 投影（T3）：实测棱线 vs 理论 OBB 边，供 GUI/回放区分渲染（MEASURED vs INFERRED）。
// ---------------------------------------------------------------------------
struct ProjectedLine2D {
  double u0 = 0.0;
  double v0 = 0.0;
  double u1 = 0.0;
  double v1 = 0.0;
  bool valid = false;  // 两个端点都在相机前方（z>0）且投影有限
};

struct ProjectedCuboidEdges {
  std::vector<ProjectedLine2D> measured;  // 实测棱线（edges_3d 中 observable=true）
  std::vector<ProjectedLine2D> inferred;  // 理论 OBB 边（12 条，从 pose+dimensions 推）
  // OK / SINGLE_FACE_ONLY / UNOBSERVABLE
  std::string status = "UNOBSERVABLE";
};

// cuboid 的 pose/edges 必须已在相机光学系（调用方负责 TF 变换到相机系；离线回放相机=base）。
ProjectedCuboidEdges project_cuboid_edges(
  const common::ObservedCuboid & cuboid, const common::CameraIntrinsics & intrinsics);
}  // namespace nvwa::perception

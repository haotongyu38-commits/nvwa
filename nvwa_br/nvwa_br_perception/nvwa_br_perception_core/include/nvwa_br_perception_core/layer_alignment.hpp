// 层间对齐（M3 + M9）：比较上下两层拟合出的 3D 几何**中心、面与对应棱线**。
//
// 为什么不是"点云质心连线"
// -----------------------
// 被遮挡后的点云质心不是真实几何中心 —— 上层把下层的顶面挡住，侧面又只看到一部分，
// 直接拿质心算"对齐"会把"偏了 20 mm"报成"偏了 3 mm"。所以这里比较的是 M2 重建出的
// 上下层 `ObservedCuboid`（中心/偏航/顶面法向/尺寸/棱线），中心由已知 350/200 尺寸
// 与可见轮廓、已关联棱线共同反推。
//
// 三条必须分开的量（重构清单 §3.2 E）
// -----------------------------------
// * dx/dy：上层相对下层的横向中心偏移；
// * delta_yaw：相对偏航（按正方形 90° 对称归一，0/90° 等价）；
// * tilt：层面法向夹角 / 整塔竖直度 —— **与中心偏移是两个不同量**，不能并成一个开关。
//
// M9 追加的第四条：**对应棱线的逐边误差**
// ---------------------------------------
// 中心偏移只是一个点之差，它答不出"到底是哪条边超了、往哪个方向修"。所以这里把上下层
// 同一个 `edge_index`（同一条 OBB 棱线）配对，逐对给出距离/夹角/端点差，
// 并汇总出 `correction_x/y`（上层相对下层应该往哪边修）。
//
// 边线证据与中心证据是**两条独立证据**，两者矛盾（边线全合格但中心超限，或反之）
// 说明至少有一条不可信 -> `edge_evidence_conflict=true`，调用方按 UNKNOWN 处理。
// 边线看不出来（可观测配对数不足）时 `edge_alignment_valid=false`，
// 此时 valid=true **只代表中心/偏航/支撑合格**，不代表边线也对齐了。
//
// 350/350 与 200/350 的差异
// ------------------------
// 350 对 350 可比较全部对应棱线；200 塔顶对 350 中段**边长不同**，边线天然不重合，
// 因此只在"同类对应棱"（同为顶面棱 / 同为竖直棱）上比较**方向与相对偏移**，
// 不要求端点重合（端点差在边长不等时必然非零，不进判据）。
//
// 本模块是纯函数，不含 ROS，可在无 ROS 环境单测。
#pragma once

#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

common::LayerAlignment align_layers(
  const common::ObservedCuboid & lower, const common::ObservedCuboid & upper,
  const common::config::LayerAlignmentConfig & config, const std::string & tower_slot = "");

double support_overlap_ratio(
  const common::ObservedCuboid & lower, const common::ObservedCuboid & upper,
  double delta_yaw_rad);

std::vector<common::EdgePairError> match_edges(
  const common::ObservedCuboid & lower, const common::ObservedCuboid & upper);

struct LayerPair {
  std::size_t lower_index = 0;
  std::size_t upper_index = 0;
  std::string tower_slot;
};

std::vector<LayerPair> pair_layers(
  const std::vector<common::ObservedCuboid> & cuboids,
  const common::config::LayerAlignmentConfig & config);

// ---------------------------------------------------------------------------
// S0：整塔层间对齐的聚合
// ---------------------------------------------------------------------------
/// @param require_edges 是否要求棱线证据（配置项 alignment_requires_edges）
common::TowerAlignmentSnapshot aggregate_tower_alignment(
  std::vector<common::LayerPairAlignment> pairs, int required_pairs, bool require_edges,
  const std::string & tower_slot = "", double stamp_s = 0.0);

int required_pair_count(int layer_count);
}  // namespace nvwa::perception

// O_transfer：传递区散件识别 —— R1 修正后 BR 最主要的一个算子。
//
// 为什么要单独一个算子
// --------------------
// 规则把 BR 的取货路径完全限定在传递区：
//
// * **3.4.1** 塔基/中段由 **TR** 从储存区取，塔顶由 **TR** 从地面第一公共区取；
// * **3.4.5** 交接只能发生在传递区（TR 可以放在地板上供 BR 拾取）；
// * **3.4.4** BR 在 L1/L2 最多带 2 件，**在地面区一件都不能带**。
//
// 所以 BR 永远看不到储存区和 5×5 棋盘 —— 把它们建成 BR 的槽位会让行为树派出
// 非法任务（例如"去棋盘拿塔顶"）。本包的世界只有：
//
//     传递区（1000×1000，术语 18）-> 逐件识别 -> 建塔处 -> 中央基座
//
// 这个算子要回答的四件事
// ----------------------
// 1. **是什么**：350 mm 件（塔基/中段，术语 11/12 同规格）还是 200 mm 件（术语 13）
// 2. **什么颜色**：红/蓝，直接决定 8.1.3 的归属
// 3. **在哪、朝哪**：base_link 下的当帧相对位姿（I2），供抓取
// 4. **能不能直接封顶**：200 件要判"朝上的面是不是纯色"，否则得先翻转（4.1.4 + 3.5.8）
//
// 不做的事
// --------
// * **不做全场欧式聚类**：只在"2D 颜色连通域给出的 ROI"内部处理点；
//   cluster_tolerance_m 仅用于把同一连通域的深度点按邻接分组。
// * **不猜层位**：塔基还是中段由行为树请求决定（术语 12：两者完全相同）。
#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/operators.hpp"

namespace nvwa::perception
{
struct PieceCandidate {
  std::string slot_id;
  std::vector<common::Vec3> points;
  common::TeamColor color = common::TeamColor::UNKNOWN;
  std::optional<double> view_angle_deg;
  int top_pixels = 0;
  double stamp_s = 0.0;
  std::optional<std::array<int, 4>> image_bbox;
  ColorProbe color_probe;
};

class TransferOperator
{
public:
  TransferOperator(
    const common::config::TransferOperatorConfig & config, const BoxOperator & box,
    const TopFaceOperator & top_face);

  const common::config::TransferOperatorConfig & config() const;

  std::pair<OperatorResult, std::optional<common::PieceObservation>> analyze(
    const PieceCandidate & candidate,
    std::optional<common::TeamColor> target_color = std::nullopt) const;

private:
  std::pair<OperatorResult, std::optional<common::PieceObservation>> analyze_heavy(
    const PieceCandidate & candidate) const;

  std::pair<OperatorResult, std::optional<common::PieceObservation>> analyze_top(
    const PieceCandidate & candidate, std::optional<common::TeamColor> target_color) const;

  std::optional<double> measure_top_edge(const std::vector<common::Vec3> & points) const;

  struct TopBandGeometry {
    double edge = 0.0;
    double short_edge = 0.0;
    common::Vec3 top_center;
    double plane_rms_m = 0.0;
  };
  std::optional<TopBandGeometry> measure_top_band(
    const std::vector<common::Vec3> & points) const;

  std::pair<OperatorResult, std::optional<common::PieceObservation>> analyze_top_coarse(
    const PieceCandidate & candidate) const;

  common::config::TransferOperatorConfig config_;
  const BoxOperator & box_;
  const TopFaceOperator & top_face_;
  double heavy_edge_;
  double top_edge_;
  double size_tolerance_;
};

std::string piece_state_label(const common::PieceObservation & observation);
}  // namespace nvwa::perception

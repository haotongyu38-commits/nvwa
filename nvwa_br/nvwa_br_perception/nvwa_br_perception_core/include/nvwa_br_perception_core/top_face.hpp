// 顶面几何：O_box / O_transfer 必须共用同一份"实测顶面"，不许各自重新截带。
//
// 为什么单独抽出来
// ----------------
// 旧实现按 **世界 Z 的最大值** 截一条 12 mm 薄带当顶面：
//
//     z_max = max(point.z);  band = {p | p.z >= z_max - 12mm};
//
// 只在"顶面几乎水平"时成立。一个 350 mm 的面倾斜 15°，自身高度差就有
// 0.35*sin15° ≈ 91 mm，12 mm 的带只切到顶上一条窄边 —— 最小外接矩形量出来的
// 尺寸自然错，于是明明看清了却被判 DIMENSION_OR_PLANE_OUT_OF_TOLERANCE。
// O_box 与 O_transfer 各有一份这种代码，所以必须一次修两处、共用同一实现。
//
// 现在的顺序：
//   1) 先对整块点做一次平面拟合。残差够小 = 这块点本身就是**一个面**，
//      直接整片当顶面用，**不再截带**（倾斜多少都不影响）。
//   2) 只有点集里混了多个面（残差大）时，才退回"竖直薄带"兜底。
//   3) 任何情况下都要求法向朝上（+Z，即重力反方向）。侧面朝外时法向近水平，
//      这时必须明确判 TOP_FACE_UNOBSERVABLE —— 不许把侧面当顶面推出位姿。
#ifndef MEIC_VISION_CORE_TOP_FACE_HPP
#define MEIC_VISION_CORE_TOP_FACE_HPP

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/types.hpp"

// 与 geometry_segmentation.hpp 保持同一别名约定。
namespace common = nvwa::facts;

namespace nvwa::perception
{

struct TopFaceConfig {
  // 竖直薄带宽度：仅在"点集混了多个面"时兜底使用。
  double band_m = 0.012;
  // 单面判定：整块点拟合残差小于它，就认为这块点是一个平面。
  double single_face_rms_m = 0.010;
  // 法向朝上的下限（cos 值）：0.80 ≈ 37°。超过这个倾角本来也不该抓。
  double min_up_dot = 0.80;
  std::size_t min_points = 12;
  // 兜底薄带里至少要有点，否则无法测量。
  std::size_t min_band_points = 12;
};

struct TopFace {
  std::vector<common::Vec3> points;  // 顶面内点（测量尺寸用它）
  common::Vec3 normal{0.0, 0.0, 1.0};
  common::Vec3 centroid;
  double rms_m = std::numeric_limits<double>::infinity();
  // true = 整片平面点（未截带）；false = 退回了竖直薄带。
  bool used_full_plane = false;
  bool valid = false;
  std::string reason;  // OK / NO_POINTS / PLANE_DEGENERATE / TOP_FACE_UNOBSERVABLE
};

// 该点集的坐标系必须与重力方向一致（+Z 向上）。相机光学系直接调用是**错的**，
// 调用方要先把点变换到 base_link。
TopFace select_top_face(
  const std::vector<common::Vec3> & points, const TopFaceConfig & config = TopFaceConfig{});

}  // namespace nvwa::perception

#endif  // MEIC_VISION_CORE_TOP_FACE_HPP

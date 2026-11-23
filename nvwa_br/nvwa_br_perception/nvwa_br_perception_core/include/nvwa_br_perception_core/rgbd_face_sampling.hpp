// 塔顶混色方向采样（P0-02）：为红/蓝方向统计建立**强证据边界**。
//
// 背景
// ----
// 原实现在 `nvwa_br_detector/src/node.cpp::publish_top_orientation()` 里直接用
// 「顶面形心 → 方形像素 ROI → 取该范围内所有红/蓝像素的深度点」。这条链路有三个漏洞：
//
// 1. RGB 与 Depth 可能是不同时刻的帧，却被当成同一帧使用（一个用 rgb 时间查 TF，
//    一个用 depth 时间查 TF），时差稍大就会红蓝分类与深度点错位；
// 2. 没有任何"点是否真在顶面上"的约束，相邻塔、背景、腕部自身都进入统计；
// 3. 点数/覆盖率没有下限，几个像素也能算出一个方向，且失败时静默不发布。
//
// 本模块只做**纯几何与门控**，不含 ROS、不含相机模型，便于单测。
// 门限数值是**开发初值**，未做真机率定，见 docs/audit/top_orientation_evidence.md。
#pragma once

#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

// ---------------------------------------------------------------------------
// RGB / Depth 同步检查
// ---------------------------------------------------------------------------
struct RgbdSyncCheck {
  bool ok = false;
  std::string reason = "RGBD_UNOBSERVED";
  double skew_s = 0.0;

  bool synced() const { return ok; }
};

// 只有**同一次采集**的 RGB 与 Depth 才能一起用于方向统计。
// 任一路缺失、尺寸不一致（未配准）、时差超限都判失败并给出原因码。
// 顶面**几何**与着色用的 RGB-D 是否来自同一批采集（R3.2）。
//
// 与 check_rgbd_sync 的区别：那个只比 RGB 与 Depth 两路。真实缺陷在于
// `observe_top()` 用采集时刻 stamp 的深度拟合平面，而 `publish_top_orientation()`
// 用的是**调用那一刻**的 wrist_image_/wrist_depth_ 快照 —— 两次回调之间若又来了
// 新帧，几何和颜色就不是同一帧，红蓝质心算出来的方向毫无意义，却没有任何检查。
//
// 失败原因码：
//   FACE_TIME_INVALID           三个时刻里有无效值（NaN/非正）
//   FACE_TIME_FUTURE            几何时刻晚于当前数据（时间回跳/时钟不一致）
//   FACE_GEOMETRY_RGBD_UNSYNCED  几何与 RGB 或 Depth 的采集时差超限
RgbdSyncCheck check_face_geometry_sync(
  double geometry_observed_at_s, double rgb_observed_at_s, double depth_observed_at_s,
  double tolerance_s);

RgbdSyncCheck check_rgbd_sync(
  double rgb_stamp_s, int rgb_width, int rgb_height,
  double depth_stamp_s, int depth_width, int depth_height,
  const common::config::TopOrientationConfig & config);

// ---------------------------------------------------------------------------
// 顶面点采样
// ---------------------------------------------------------------------------
struct ColoredPoint {
  common::Vec3 point_base;
  common::TeamColor color = common::TeamColor::UNKNOWN;
};

struct FaceSampleOutcome {
  bool ok = false;
  std::string reason = "FACE_UNOBSERVED";
  std::vector<common::Vec3> red_points;
  std::vector<common::Vec3> blue_points;
  int face_points = 0;        // 落在顶面平面带 + 半径内的点数（不论颜色）
  double color_coverage = 0.0;
  // 入选点在面内的最大横向半径。用来发现"只采到面心一小块"这种情况：
  // 点数够、覆盖率够，但 max_in_plane_radius 远小于半对角线，说明镜头只看到局部。
  double max_in_plane_radius_m = 0.0;  // (红+蓝) / face_points

  int color_points() const
  {
    return static_cast<int>(red_points.size() + blue_points.size());
  }
};

// 以顶面平面（法向 + 形心）与已知边长建立证据边界：
// 1. 点到面距离 <= face_plane_tolerance_m（剔除背景与相邻块）；
// 2. 面内半径 <= 半对角线 - edge_inset_m（剔除面外但恰好共面的点）；
// 3. 红、蓝各自点数与覆盖率都有下限，任一项不足返回 UNKNOWN 原因码。
FaceSampleOutcome collect_face_samples(
  const common::Vec3 & face_normal, const common::Vec3 & face_centroid,
  const std::vector<ColoredPoint> & samples,
  const common::config::TopOrientationConfig & config);
}  // namespace nvwa::perception

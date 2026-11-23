// 局部 RGB-D 实例分割：把"一个颜色连通域"拆成"若干个真正的三维物体实例"。
//
// 为什么需要它
// -----------
// 颜色连通域（preprocess 的 ColorCandidate）只回答"画面上哪块像素像红/蓝"。
// 比赛场地**没有干净背景**：红色横幅、墙壁、显示器、桌面杂物都能连通成一大片，
// 一个连通域的 bbox 能横跨整个画面（现场截图里出现过 `RED 1081x648`）。
// 把那个 bbox 当"方块"，后续所有几何与语义判据都被喂了错的前提。
//
// 本模块只做一件事：**用深度连续性把二维候选切成三维实例**。
//   * 深度不连续的边界 = 物体边界（遮挡边界）；
//   * 同一物体内部颜色断裂（阴影、反光、弱纹理）允许被几何连起来；
//   * 同色但深度明显不同的区域必须拆开（背景横幅 vs 前方方块）。
//
// 它**不判"是不是方块"**。判尺寸、判面数、判可抓是 cuboid/transfer 的事。
// 这里只保证交给下游的那批点，属于**同一个三维物体**。
//
// 与既有模块的分工
// --------------
// * preprocess::scan()      —— 2D：色度 -> 连通域 -> 候选（宽松召回，允许大量背景假候选）
// * 本模块                  —— 2.5D：候选 + 深度 -> 若干三维实例（严格拆分）
// * cuboid / transfer       —— 3D：实例 -> 平面/棱线/尺寸 -> 是否可信方块
// * node / pipeline         —— 语义：事实、跟踪、时效、可抓门控
//
// 失败必须**分类**，不能都塞进 AMBIGUOUS_SIZE：没有深度、深度不连续、
// 多深度层、背景粘连、几何不可观测，是五种完全不同的原因，修法也不同。
#pragma once

#include <array>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/preprocess.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

// 带像素坐标的三维点。
//
// **像素坐标不能省**：没有它就无法把几何结论回投到画面上核对（"这条棱线真的
// 贴在那个物体边缘上吗"），也无法回答"这块几何覆盖了哪些颜色命中像素"。
// 只存 XYZ 的中间件，最后一定会退化成"看起来对"的黑箱。
struct PixelPoint3D {
  int u = 0;
  int v = 0;
  common::Vec3 point;      // 相机光学系，米（Z 向前）
  double depth_m = 0.0;
  bool color_hit = false;  // 该像素是否落在本候选的颜色 mask 内
};

// 单个实例的几何结论。
enum class SegmentState {
  SEGMENTED,             // 成功切出一个深度连续的三维实例
  INSUFFICIENT_DEPTH,    // 点太少 / 有效深度太少，无法作为实例
  DEPTH_DISCONTINUITY,   // 候选被深度边界切断，只保住了一部分
  MULTIPLE_DEPTH_LAYERS, // 同一颜色候选跨越多个深度层（典型：同色背景 + 前景）
  BACKGROUND_CONNECTED,  // 连进了背景：深度跨度/空间跨度超出物体量级
  GEOMETRY_UNOBSERVABLE, // 点都在一条线/一个点附近，几何退化
  INSTANCE_OUTSIDE_ROI,  // 内部坐标错误：实例 bbox 越过传入搜索 ROI，必须拒绝
};

const char * to_string(SegmentState state);

// 一次分割/单个实例的低开销统计。只在阶段结束时汇总，不逐像素写日志。
// input_bbox 是调用方传入的搜索窗，effective_bbox 是裁到图像后的实际搜索窗；
// 两者与 instance_bbox 都使用闭区间坐标。
struct SegmentationTrace {
  std::size_t roi_pixels = 0;
  std::size_t valid_depth_pixels = 0;
  std::size_t color_mask_pixels = 0;
  std::size_t seed_pixels = 0;
  std::size_t grown_pixels = 0;
  std::size_t stored_points = 0;
  std::size_t outside_color_pixels = 0;
  double growth_ratio = 0.0;
  double outside_color_ratio = 0.0;
  std::array<int, 4> input_bbox{{0, 0, 0, 0}};
  std::array<int, 4> effective_bbox{{0, 0, 0, 0}};
  std::array<int, 4> instance_bbox{{0, 0, 0, 0}};
  double depth_min_m = std::numeric_limits<double>::quiet_NaN();
  double depth_max_m = std::numeric_limits<double>::quiet_NaN();
  double depth_span_m = 0.0;
  double extent_m = 0.0;
  bool instance_inside_roi = true;
  std::string status;
  std::string reason;
};

struct SegmentedObject {
  int instance_id = -1;          // 本帧内唯一（0 起）
  SegmentState state = SegmentState::GEOMETRY_UNOBSERVABLE;
  std::string reason;            // 人读原因（进诊断/日志）
  std::vector<PixelPoint3D> points;
  std::array<int, 4> pixel_bbox{{0, 0, 0, 0}};  // 该实例在整幅图中的像素范围
  int color_hit_count = 0;       // 其中有颜色命中的像素数
  // 深度统计（米）。**按点集算，不按 bbox 算**——bbox 里有背景。
  double depth_min_m = std::numeric_limits<double>::quiet_NaN();
  double depth_max_m = std::numeric_limits<double>::quiet_NaN();
  double depth_median_m = std::numeric_limits<double>::quiet_NaN();
  // 三维跨度（米）：用来判"这到底像不像一个桌面上的物体"。
  double extent_m = std::numeric_limits<double>::quiet_NaN();
  SegmentationTrace trace;

  std::size_t point_count() const { return points.size(); }
  bool usable() const { return state == SegmentState::SEGMENTED; }
};

// 输入：一次采集的深度 + 内参 + 候选 ROI + 颜色掩膜。
//
// **必须来自同一次采集**：RGB 与 Depth 的时间差超过同步门限时，调用方应当
// 根本不调用本模块（同步判据在 node 侧，60 ms 不允许放宽）。
struct SegmentationInput {
  const DepthImage * depth = nullptr;
  common::CameraIntrinsics intrinsics;
  std::array<int, 4> bbox{{0, 0, 0, 0}};  // 候选 bbox（整幅图坐标，闭区间语义同 ColorComponent）
  const ColorComponentMask * mask = nullptr;  // 颜色掩膜；为空则没有种子
  double unit_scale = 0.001;   // 深度原始单位 -> 米（16UC1 = 毫米）
  double min_range_m = 0.15;   // 太近的点不可信（贴镜头/遮挡物）
  double max_range_m = 1.50;   // 太远的点不是"桌上的件"
  // 深度不连续判定：相邻像素深度差超过它就算不同的物体。
  // 40 mm 是"物体边缘"的量级；小于它就要求相机在 1 m 处优于 4 cm 精度，做不到。
  double depth_jump_m = 0.040;
  // Preview-only optional color support halo. -1 disables, original behavior.
  // In handheld bench mode limit growth to <=N pixels away from valid color seeds.
  // NOT a V3 dimension/semantic threshold; production remains -1.
  int color_halo_px = -1;
  int min_points = 60;         // 实例最少点数（再少就是噪点，不是物体）
  int max_objects = 4;         // 单候选最多切出几个实例
  // 深度跨度上限：一个桌上的方块，可见点深度跨度不可能这么大。
  // 超过就说明连进了桌面/背景（背景粘连），必须判 BACKGROUND_CONNECTED 而不是硬拟合。
  double max_depth_span_m = 0.40;
  // 三维跨度上限：物体包围盒对角线。超过说明这块几何不是"一个件"。
  double max_extent_m = 0.80;
};

struct SegmentationResult {
  // OK / DEPTH_MISSING / DEGENERATE_INTRINSICS / ROI_EMPTY / NO_SEED /
  // NO_INSTANCE / MULTIPLE_DEPTH_LAYERS
  std::string status = "OK";
  // 按点数降序；instance_id 已按此顺序重编号。
  //
  // **含被判不可用的实例**（INSUFFICIENT_DEPTH / BACKGROUND_CONNECTED / ...）：
  // 那些是诊断的依据，不能悄悄丢掉——否则界面上只剩"没有结果"，说不清为什么。
  // 要拿"可用几何"请用 usable_objects() 或 object.usable() 过滤。
  std::vector<SegmentedObject> objects;
  int considered_pixels = 0;   // ROI 内参与判定的像素数
  int valid_depth_pixels = 0;  // 其中有有效深度的
  int color_hit_pixels = 0;    // 其中颜色命中的
  int seed_count = 0;          // 实际用来做区域生长的种子数
  int depth_layers = 0;        // 切出的深度层数（= 候选实例数，含被拒的）
  double depth_jump_m_used = 0.0;
  SegmentationTrace trace;

  // ok() 只回答"这次分割有没有给出可用几何"，**不等于**"这一定是方块"。
  // 切成多个深度层是合法结果（两个同色件），所以也算 ok。
  bool ok() const
  {
    return status == "OK" || status == "MULTIPLE_DEPTH_LAYERS" ||
           status == "DEPTH_DISCONTINUITY";
  }
  bool split_by_depth() const { return status == "MULTIPLE_DEPTH_LAYERS"; }
  int usable_objects() const
  {
    int count = 0;
    for (const SegmentedObject & object : objects) {
      if (object.usable()) {
        count += 1;
      }
    }
    return count;
  }
};

// 局部 RGB-D 实例分割。
//
// 纯函数、无 ROS、无全局状态：同样的输入永远给同样的输出（种子按下标顺序、
// 邻居按固定顺序遍历），这样才能写出可复现的回归测试。
SegmentationResult segment_rgbd_instances(const SegmentationInput & input);

}  // namespace nvwa::perception

// 局部 RGB-D 实例分割实现。
//
// 算法刻意做得**简单且确定**（不是"能跑就行"，而是"能被测试钉住"）：
//
//   1. 只在候选 bbox 内建局部栅格，不碰全帧（720P 全帧点云在这台机器上做不了实时）；
//   2. 种子 = 颜色命中且深度有效的像素；
//   3. 从种子做**深度连续**的区域生长：相邻像素深度差超过 depth_jump 就断开；
//      允许长进没有颜色命中的像素（阴影、反光、弱纹理、可见侧面），
//      因为"同一个物体上颜色断了"不该被切成两个物体；
//   4. 每个连通块算点数/深度跨度/三维跨度，据此分类；
//   5. 同一候选切出多个块 -> 明确报 MULTIPLE_DEPTH_LAYERS。
//
// 为什么用"与**上一个像素**比深度"而不是"与种子比"：
// 斜视一个平面时，离种子越远深度差越大，与种子比会把一个平面切成同心环；
// 与邻居比只判断"这两点之间有没有跳变"，正是遮挡边界的定义。
// 代价是缓慢的斜面可能被一路吞并（台阶状），所以还有 max_depth_span_m /
// max_extent_m 两道整体闸门兜底。
#include "nvwa_br_perception_core/geometry_segmentation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace nvwa::perception
{

  const char *to_string(SegmentState state)
  {
    switch (state)
    {
    case SegmentState::SEGMENTED:
      return "SEGMENTED";
    case SegmentState::INSUFFICIENT_DEPTH:
      return "INSUFFICIENT_DEPTH";
    case SegmentState::DEPTH_DISCONTINUITY:
      return "DEPTH_DISCONTINUITY";
    case SegmentState::MULTIPLE_DEPTH_LAYERS:
      return "MULTIPLE_DEPTH_LAYERS";
    case SegmentState::BACKGROUND_CONNECTED:
      return "BACKGROUND_CONNECTED";
    case SegmentState::GEOMETRY_UNOBSERVABLE:
      return "GEOMETRY_UNOBSERVABLE";
    case SegmentState::INSTANCE_OUTSIDE_ROI:
      return "INSTANCE_OUTSIDE_ROI";
    }
    return "GEOMETRY_UNOBSERVABLE";
  }

  namespace
  {

    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

    bool finite_positive(double value)
    {
      return std::isfinite(value) && value > 0.0;
    }

    double median_of(std::vector<double> values)
    {
      if (values.empty())
      {
        return kNaN;
      }
      const std::size_t mid = values.size() / 2;
      std::nth_element(values.begin(), values.begin() + static_cast<long>(mid), values.end());
      double result = values[mid];
      if (values.size() % 2 == 0)
      {
        // 偶数个：取中间两个的平均。mid-1 在 nth_element 之后不保证是次大值，
        // 所以再取一次最大值（范围很小，代价可忽略）。
        const double lower = *std::max_element(values.begin(), values.begin() + static_cast<long>(mid));
        result = 0.5 * (lower + result);
      }
      return result;
    }

    // 单个连通块的中间结果（在栅格下标空间里）。
    struct ComponentBuild
    {
      std::vector<PixelPoint3D> points;
      std::array<int, 4> bbox{{0, 0, 0, 0}};
      std::size_t grown_pixels = 0;
      std::size_t seed_pixels = 0;
      std::size_t outside_color_pixels = 0;
      // 区域生长撞到点数上限：这块东西比一个件大得多（背景横幅/整面墙）。
      // **不能靠"停止生长"来处理**——那样剩余像素会变成第二个实例，
      // 于是"一块大背景"被切成两个"小物体"，反而更像件了。必须整体判不可用。
      bool overflow = false;
    };

  } // namespace

  SegmentationResult segment_rgbd_instances(const SegmentationInput &input)
  {
    SegmentationResult result;
    result.trace.input_bbox = input.bbox;

    // ---- 1. 入参校验：任何一项不对都必须**明确报错并返回空**，不能"尽力而为" ----
    if (input.depth == nullptr || input.depth->values.empty())
    {
      result.status = "DEPTH_MISSING";
      result.trace.status = result.status;
      return result;
    }
    const DepthImage &depth = *input.depth;
    const common::CameraIntrinsics &intr = input.intrinsics;
    if (!finite_positive(intr.fx) || !finite_positive(intr.fy))
    {
      result.status = "DEGENERATE_INTRINSICS";
      result.trace.status = result.status;
      return result;
    }
    if (depth.width <= 0 || depth.height <= 0 ||
        static_cast<std::size_t>(depth.width) * static_cast<std::size_t>(depth.height) !=
            depth.values.size())
    {
      result.status = "ROI_EMPTY";
      result.trace.status = result.status;
      return result;
    }
    // 内参与深度尺寸不一致时，反投影会整体缩放错。
    // 宁可不做，也不能给出一份"看起来正常"的错误几何。
    if (intr.width > 0 && intr.height > 0 &&
        (intr.width != depth.width || intr.height != depth.height))
    {
      result.status = "ROI_EMPTY";
      result.trace.status = result.status;
      return result;
    }

    const int x0 = std::max(0, input.bbox[0]);
    const int y0 = std::max(0, input.bbox[1]);
    const int x1 = std::min(depth.width - 1, input.bbox[2]);
    const int y1 = std::min(depth.height - 1, input.bbox[3]);
    if (x1 < x0 || y1 < y0)
    {
      result.status = "ROI_EMPTY";
      result.trace.status = result.status;
      return result;
    }
    result.trace.effective_bbox = {{x0, y0, x1, y1}};

    const int roi_w = x1 - x0 + 1;
    const int roi_h = y1 - y0 + 1;
    const std::size_t roi_size = static_cast<std::size_t>(roi_w) * static_cast<std::size_t>(roi_h);
    result.trace.roi_pixels = roi_size;

    const double jump = std::max(1e-4, input.depth_jump_m);
    result.depth_jump_m_used = jump;

    // ---- 2. 局部栅格：深度（米，无效为 NaN）+ 颜色命中 + 已访问 ----
    std::vector<double> depth_m(roi_size, kNaN);
    std::vector<std::uint8_t> color_hit(roi_size, 0);
    std::vector<std::uint8_t> visited(roi_size, 0);
    std::vector<int> seeds;
    seeds.reserve(1024);

    for (int v = y0; v <= y1; ++v)
    {
      for (int u = x0; u <= x1; ++u)
      {
        const std::size_t local = static_cast<std::size_t>(v - y0) * static_cast<std::size_t>(roi_w) +
                                  static_cast<std::size_t>(u - x0);
        result.considered_pixels += 1;

        const bool hit = input.mask != nullptr && !input.mask->empty() && input.mask->at(u, v);
        if (hit)
        {
          result.trace.color_mask_pixels += 1;
        }

        const float raw = depth.values[static_cast<std::size_t>(v) *
                                           static_cast<std::size_t>(depth.width) +
                                       static_cast<std::size_t>(u)];
        const double meters = static_cast<double>(raw) * input.unit_scale;
        if (!std::isfinite(meters) || meters <= 0.0 ||
            meters < input.min_range_m || meters > input.max_range_m)
        {
          continue; // 0 / NaN / Inf / 太近 / 太远：都不是可用几何
        }
        depth_m[local] = meters;
        result.valid_depth_pixels += 1;
        result.trace.valid_depth_pixels += 1;

        if (hit)
        {
          color_hit[local] = 1;
          result.color_hit_pixels += 1;
          seeds.push_back(static_cast<int>(v - y0) * roi_w + (u - x0));
        }
      }
    }

    if (seeds.empty())
    {
      // 没有颜色种子就不做几何。**这不代表没有物体**——只代表"颜色没有给出起点"。
      // 几何优先（depth-first proposal）是后续独立任务，不在本模块里偷偷实现。
      result.status = "NO_SEED";
      result.trace.status = result.status;
      return result;
    }
    result.seed_count = static_cast<int>(seeds.size());
    result.trace.seed_pixels = seeds.size();

    // Optional bench-only color-anchored flood-fill halo. 8-connected geodesic
    // distance from color seeds, independent of depth (depth is checked below).
    // The original unlimited 3D algorithm is untouched when color_halo_px=-1.
    std::vector<std::uint8_t> color_distance;
    if (input.color_halo_px >= 0) {
      color_distance.assign(roi_size, 255);
      std::vector<int> queue;
      queue.reserve(roi_size);
      for (const int seed : seeds) {
        if (color_distance[static_cast<std::size_t>(seed)] != 0) {
          color_distance[static_cast<std::size_t>(seed)] = 0;
          queue.push_back(seed);
        }
      }
      const int halo = std::min(254, std::max(0, input.color_halo_px));
      for (std::size_t qi = 0; qi < queue.size(); ++qi) {
        const int current = queue[qi];
        const int dist = color_distance[static_cast<std::size_t>(current)];
        if (dist >= halo) continue;
        const int cx = current % roi_w, cy = current / roi_w;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) continue;
          const int nx = cx + dx, ny = cy + dy;
          if (nx < 0 || ny < 0 || nx >= roi_w || ny >= roi_h) continue;
          const std::size_t next = static_cast<std::size_t>(ny) * roi_w + nx;
          if (color_distance[next] > dist + 1) {
            color_distance[next] = static_cast<std::uint8_t>(dist + 1);
            queue.push_back(static_cast<int>(next));
          }
        }
      }
    }

    // ---- 3. 深度连续区域生长（固定邻居顺序，保证可复现） ----
    // 点数上限是**健壮性护栏**（防止整面墙被当成一个件），不是尺寸判据。
    // 旧值 20000 是按像素拍的，会按构造拒掉合法目标：最大合法件 350 mm 在
    // 焦距 606 px 下占 (0.35*606/d)^2 像素——d=1.5m 时才 20000，d=1.0m 是
    // ~45000，d=0.8m 是 ~70000。也就是说 1.5 m 以内的 350 mm 块必然判成
    // BACKGROUND_CONNECTED（现场实测 records_C：0.99 m 的 350 mm 立方体 5 万点被拒）。
    // 改为与 node.cpp 掩码尺寸上限一致的 200000：仍能拒掉远处整面墙
    // （3 m 处占满画面约 50 万点），同时覆盖最近工作距离 0.5 m 的 350 mm 件。
    const std::size_t max_points_per_object =
        std::max<std::size_t>(static_cast<std::size_t>(input.min_points) * 64, 200000);

    static const int kNeighbor[8][2] = {
        {-1, -1},
        {0, -1},
        {1, -1},
        {-1, 0},
        {1, 0},
        {-1, 1},
        {0, 1},
        {1, 1},
    };

    std::vector<ComponentBuild> components;
    std::vector<int> stack;

    for (const int seed : seeds)
    {
      if (visited[static_cast<std::size_t>(seed)] != 0)
      {
        continue;
      }
      ComponentBuild build;
      stack.clear();
      stack.push_back(seed);
      visited[static_cast<std::size_t>(seed)] = 1;

      // 下面记录的是整幅图坐标，初始化也必须使用整幅图坐标。
      // 旧代码用 roi_w/roi_h 初始化，ROI 位于右下方时会凭空把实例左上角拉到
      // (roi_w, roi_h)，制造出跨越搜索窗的超大 bbox。
      int min_u = x1 + 1, min_v = y1 + 1, max_u = x0 - 1, max_v = y0 - 1;

      while (!stack.empty())
      {
        const int current = stack.back();
        stack.pop_back();
        const int cy = current / roi_w;
        const int cx = current % roi_w;

        const double z = depth_m[static_cast<std::size_t>(current)];
        PixelPoint3D sample;
        sample.u = x0 + cx;
        sample.v = y0 + cy;
        sample.depth_m = z;
        sample.color_hit = color_hit[static_cast<std::size_t>(current)] != 0;
        sample.point = common::Vec3(
            (static_cast<double>(sample.u) - intr.cx) * z / intr.fx,
            (static_cast<double>(sample.v) - intr.cy) * z / intr.fy,
            z);

        build.grown_pixels += 1;
        if (sample.color_hit)
        {
          build.seed_pixels += 1;
        }
        else
        {
          build.outside_color_pixels += 1;
        }
        min_u = std::min(min_u, sample.u);
        max_u = std::max(max_u, sample.u);
        min_v = std::min(min_v, sample.v);
        max_v = std::max(max_v, sample.v);

        if (!build.overflow)
        {
          build.points.push_back(sample);
          if (build.points.size() >= max_points_per_object)
          {
            // 撞上限之后**继续把整片区域走完**（只标记已访问、不再收集点）：
            // 否则剩下的像素会变成第二个实例，"一大块背景"被切成两个"小物体"，
            // 反而更像件了。整块标记为不可用才是对的。
            build.overflow = true;
          }
        }

        for (const auto &offset : kNeighbor)
        {
          const int nx = cx + offset[0];
          const int ny = cy + offset[1];
          if (nx < 0 || ny < 0 || nx >= roi_w || ny >= roi_h)
          {
            continue;
          }
          const std::size_t next = static_cast<std::size_t>(ny) * static_cast<std::size_t>(roi_w) +
                                   static_cast<std::size_t>(nx);
          if (visited[next] != 0)
          {
            continue;
          }
          if (!color_distance.empty() &&
              color_distance[next] > static_cast<std::uint8_t>(
                std::min(254, std::max(0, input.color_halo_px)))) {
            continue; // preview-only: never flood far beyond valid color seed support
          }
          const double nz = depth_m[next];
          if (std::isnan(nz))
          {
            continue; // 无效深度不能穿越（洞就是洞）
          }
          // **深度连续性判据**：与当前像素比，不跟种子比（见文件头）。
          if (std::fabs(nz - z) > jump)
          {
            continue; // 遮挡边界：这里就是物体边界
          }
          visited[next] = 1;
          stack.push_back(static_cast<int>(next));
        }
      }

      build.bbox = {{min_u, min_v, max_u, max_v}};
      result.trace.grown_pixels += build.grown_pixels;
      result.trace.stored_points += build.points.size();
      result.trace.outside_color_pixels += build.outside_color_pixels;
      components.push_back(std::move(build));
    }

    result.depth_layers = static_cast<int>(components.size());

    // ---- 4. 分类：每个块到底能不能当一个"三维实例" ----
    std::vector<SegmentedObject> kept;
    int rejected_short = 0;
    for (auto &component : components)
    {
      SegmentedObject object;
      object.points = std::move(component.points);
      object.pixel_bbox = component.bbox;
      object.color_hit_count = static_cast<int>(component.seed_pixels);
      object.trace.input_bbox = input.bbox;
      object.trace.effective_bbox = result.trace.effective_bbox;
      object.trace.instance_bbox = object.pixel_bbox;
      object.trace.roi_pixels = result.trace.roi_pixels;
      object.trace.valid_depth_pixels = result.trace.valid_depth_pixels;
      object.trace.color_mask_pixels = result.trace.color_mask_pixels;
      object.trace.seed_pixels = component.seed_pixels;
      object.trace.grown_pixels = component.grown_pixels;
      object.trace.stored_points = object.points.size();
      object.trace.outside_color_pixels = component.outside_color_pixels;
      object.trace.growth_ratio = static_cast<double>(component.grown_pixels) /
        static_cast<double>(std::max<std::size_t>(component.seed_pixels, 1U));
      object.trace.outside_color_ratio = static_cast<double>(component.outside_color_pixels) /
        static_cast<double>(std::max<std::size_t>(component.grown_pixels, 1U));

      std::vector<double> depths;
      depths.reserve(object.points.size());
      double min_x = 1e9, min_y = 1e9, min_z = 1e9;
      double max_x = -1e9, max_y = -1e9, max_z = -1e9;
      for (const PixelPoint3D &sample : object.points)
      {
        depths.push_back(sample.depth_m);
        min_x = std::min(min_x, sample.point.x);
        max_x = std::max(max_x, sample.point.x);
        min_y = std::min(min_y, sample.point.y);
        max_y = std::max(max_y, sample.point.y);
        min_z = std::min(min_z, sample.point.z);
        max_z = std::max(max_z, sample.point.z);
      }
      if (!depths.empty())
      {
        object.depth_min_m = *std::min_element(depths.begin(), depths.end());
        object.depth_max_m = *std::max_element(depths.begin(), depths.end());
        object.depth_median_m = median_of(depths);
        object.trace.depth_min_m = object.depth_min_m;
        object.trace.depth_max_m = object.depth_max_m;
        const double dx = max_x - min_x;
        const double dy = max_y - min_y;
        const double dz = max_z - min_z;
        object.extent_m = std::sqrt(dx * dx + dy * dy + dz * dz);
        object.trace.depth_span_m = object.depth_max_m - object.depth_min_m;
        object.trace.extent_m = object.extent_m;

        const double span = object.depth_max_m - object.depth_min_m;
        // 三个方向里最小的两个：都接近 0 说明点退化成一条线/一个点。
        double axes[3] = {dx, dy, dz};
        std::sort(axes, axes + 3);
        const bool degenerate = axes[1] < 0.005;

        if (component.overflow)
        {
          object.state = SegmentState::BACKGROUND_CONNECTED;
          object.reason = "点数超过上限 " + std::to_string(max_points_per_object) +
                          "（疑似连入背景/整面墙，不是一个件）";
        }
        else if (object.points.size() < static_cast<std::size_t>(std::max(1, input.min_points)))
        {
          object.state = SegmentState::INSUFFICIENT_DEPTH;
          object.reason = "点数不足（" + std::to_string(object.points.size()) + " < " +
                          std::to_string(input.min_points) + "）";
        }
        else if (span > input.max_depth_span_m)
        {
          // 深度跨度像"从桌面一直连到远处背景"：这块几何不是单个物体。
          object.state = SegmentState::BACKGROUND_CONNECTED;
          object.reason = "深度跨度 " + std::to_string(static_cast<int>(span * 1000.0)) +
                          " mm 超过上限 " + std::to_string(static_cast<int>(input.max_depth_span_m * 1000.0)) +
                          " mm（疑似连入桌面/背景）";
        }
        else if (object.extent_m > input.max_extent_m)
        {
          object.state = SegmentState::BACKGROUND_CONNECTED;
          object.reason = "三维跨度过大（" + std::to_string(static_cast<int>(object.extent_m * 1000.0)) +
                          " mm）";
        }
        else if (degenerate)
        {
          object.state = SegmentState::GEOMETRY_UNOBSERVABLE;
          object.reason = "点集退化（近似共线/共点），无法定义平面或体积";
        }
        else
        {
          object.state = SegmentState::SEGMENTED;
          if (components.size() > 1)
          {
            object.reason = "同色候选被深度边界切开（本块是其中一层）";
          }
        }
      }
      else
      {
        object.state = SegmentState::INSUFFICIENT_DEPTH;
        object.reason = "无有效深度点";
      }

      if (object.state == SegmentState::INSUFFICIENT_DEPTH)
      {
        rejected_short += 1;
      }
      object.trace.instance_inside_roi =
        object.pixel_bbox[0] >= x0 && object.pixel_bbox[1] >= y0 &&
        object.pixel_bbox[2] <= x1 && object.pixel_bbox[3] <= y1;
      if (!object.trace.instance_inside_roi)
      {
        object.state = SegmentState::INSTANCE_OUTSIDE_ROI;
        object.reason = "实例 bbox 越过输入 ROI（内部坐标不变量失败）";
      }
      object.trace.status = to_string(object.state);
      object.trace.reason = object.reason;
      kept.push_back(std::move(object));
    }

    // ---- 5. 排序 + 编号：大块在前，instance_id 稳定可复现 ----
    std::stable_sort(
        kept.begin(), kept.end(),
        [](const SegmentedObject &lhs, const SegmentedObject &rhs)
        {
          return lhs.points.size() > rhs.points.size();
        });
    if (static_cast<int>(kept.size()) > std::max(1, input.max_objects))
    {
      kept.resize(static_cast<std::size_t>(std::max(1, input.max_objects)));
    }
    for (std::size_t i = 0; i < kept.size(); ++i)
    {
      kept[i].instance_id = static_cast<int>(i);
    }
    result.objects = std::move(kept);

    // ---- 6. 结果状态：数量关系本身也是证据 ----
    int usable = 0;
    bool outside_roi = false;
    for (const SegmentedObject &object : result.objects)
    {
      if (object.usable())
      {
        usable += 1;
      }
      if (object.state == SegmentState::INSTANCE_OUTSIDE_ROI)
      {
        outside_roi = true;
      }
      if (std::isfinite(object.depth_min_m) &&
          (!std::isfinite(result.trace.depth_min_m) || object.depth_min_m < result.trace.depth_min_m))
      {
        result.trace.depth_min_m = object.depth_min_m;
      }
      if (std::isfinite(object.depth_max_m) &&
          (!std::isfinite(result.trace.depth_max_m) || object.depth_max_m > result.trace.depth_max_m))
      {
        result.trace.depth_max_m = object.depth_max_m;
      }
      if (std::isfinite(object.extent_m))
      {
        result.trace.extent_m = std::max(result.trace.extent_m, object.extent_m);
      }
    }
    result.trace.instance_inside_roi = !outside_roi;
    if (std::isfinite(result.trace.depth_min_m) && std::isfinite(result.trace.depth_max_m))
    {
      result.trace.depth_span_m = result.trace.depth_max_m - result.trace.depth_min_m;
    }
    if (outside_roi)
    {
      result.status = "INSTANCE_OUTSIDE_ROI";
      result.trace.reason = "至少一个实例违反 instance_bbox ⊆ input_bbox";
    }
    else if (result.objects.empty() || usable == 0)
    {
      result.status = rejected_short > 0 ? "NO_INSTANCE" : "NO_INSTANCE";
      if (!result.objects.empty())
      {
        result.trace.reason = result.objects.front().reason;
      }
    }
    else if (components.size() > 1 && usable >= 2)
    {
      // 一个颜色候选里存在**多个深度层**：同色背景 + 前景，或两个挨着的同色件。
      // 这是现场截图里最主要的一类假候选来源，必须显式报出来，不能默默只取最大的。
      result.status = "MULTIPLE_DEPTH_LAYERS";
    }
    else if (components.size() > 1)
    {
      result.status = "DEPTH_DISCONTINUITY";
    }
    else
    {
      result.status = "OK";
    }
    result.trace.growth_ratio = static_cast<double>(result.trace.grown_pixels) /
      static_cast<double>(std::max<std::size_t>(result.trace.seed_pixels, 1U));
    result.trace.outside_color_ratio = static_cast<double>(result.trace.outside_color_pixels) /
      static_cast<double>(std::max<std::size_t>(result.trace.grown_pixels, 1U));
    result.trace.status = result.status;
    return result;
  }

} // namespace nvwa::perception

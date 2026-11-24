#include "relocalization_cloud_filter/cloud_filter.hpp"

#include <cmath>
#include <string>

#include <pcl/filters/voxel_grid.h>

namespace nvwa
{
namespace relocalization
{

std::string validateParams(const FilterParams & params)
{
  if (!std::isfinite(params.ceiling_height_m)) {
    return "ceiling_height_m 必须是有限数";
  }
  if (params.ceiling_height_m < 0.0) {
    return "ceiling_height_m 不能为负（用 0 表示关闭）";
  }
  if (!std::isfinite(params.floor_cut_m) || params.floor_cut_m < 0.0) {
    return "floor_cut_m 非法（用 0 表示关闭）";
  }
  if (!std::isfinite(params.self_radius_m) || params.self_radius_m < 0.0) {
    return "self_radius_m 非法";
  }
  if (params.self_radius_m > 2.0) {
    return "self_radius_m > 2 m：这不是「自车」，会把整片场地删掉，拒绝启动";
  }
  if (!std::isfinite(params.voxel_size_m) || params.voxel_size_m < 0.0) {
    return "voxel_size_m 非法（用 0 表示不降采样）";
  }
  if (params.voxel_size_m > 0.5) {
    return "voxel_size_m > 0.5 m：配准会失去几何细节，拒绝启动";
  }
  if (!std::isfinite(params.max_range_m) || params.max_range_m < 0.0) {
    return "max_range_m 非法（用 0 表示不限）";
  }
  for (double v : params.self_center) {
    if (!std::isfinite(v)) {
      return "self_center 必须是有限数（TF 拿不到就别调这个函数）";
    }
  }
  return "";
}

FilterResult filterCloud(const Cloud & input, const FilterParams & params, double platform_z)
{
  FilterResult result;
  result.cloud.reset(new Cloud);
  result.stats.input_points = input.size();

  // 平台高度不可信时**不做高度过滤**：宁可用带天花板的点云，
  // 也不能用错误的平台高度把有效结构切掉（那会让 GICP 直接配错）。
  const bool platform_ok = platformZUsable(platform_z);
  result.stats.platform_z_invalid = !platform_ok;

  const bool ceiling_on = platform_ok && params.ceiling_height_m > 0.0;
  const bool floor_on = platform_ok && params.floor_cut_m > 0.0;
  const bool height_on = ceiling_on || floor_on;
  result.stats.ceiling_filter_active = ceiling_on;

  const double z_max = platform_z + params.ceiling_height_m;
  const double z_min = platform_z - params.floor_cut_m;
  const double self_sq = params.self_radius_m * params.self_radius_m;
  const double fx = params.self_center[0];
  const double fy = params.self_center[1];
  const double fz = params.self_center[2];
  const double range_sq = params.max_range_m > 0.0 ? params.max_range_m * params.max_range_m : -1.0;

  result.cloud->reserve(input.size());
  for (const auto & p : input.points) {
    // 1) 非有限值：NaN 会污染 GICP 的协方差，必须在最前面删
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      ++result.stats.removed_non_finite;
      continue;
    }

    // 2) 自车：以 self_center 为球心（雷达自身系时它是原点）
    const double dx = p.x - fx;
    const double dy = p.y - fy;
    const double dz = p.z - fz;
    const double d2 = dx * dx + dy * dy + dz * dz;
    if (self_sq > 0.0 && d2 < self_sq) {
      ++result.stats.removed_self;
      continue;
    }

    // 3) 高度：相对当前平台，支持多层场地
    if (height_on) {
      const bool above = ceiling_on && p.z > z_max;
      const bool below = floor_on && p.z < z_min;
      if (above || below) {
        ++result.stats.removed_height;
        continue;
      }
    }

    // 4) 距离：同样以自车中心为球心
    if (range_sq > 0.0 && d2 > range_sq) {
      ++result.stats.removed_range;
      continue;
    }

    result.cloud->push_back(p);
  }

  // 5) 体素下采样放最后：前面统计的是"物理原因"，这里是"等价合并"
  if (params.voxel_size_m > 0.0 && !result.cloud->empty()) {
    Cloud::Ptr downsampled(new Cloud);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(result.cloud);
    const float leaf = static_cast<float>(params.voxel_size_m);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*downsampled);
    result.cloud.swap(downsampled);
  }

  result.stats.output_points = result.cloud->size();
  return result;
}

}  // namespace relocalization
}  // namespace nvwa

// 重定位专用点云过滤（A05）。
//
// 为什么必须单独一层：small_gicp 拿到的源点云如果混进机器人自身、天花板、
// 五色石这类"会上线消失"的东西，配准会持续往错的方向拉，而且配准残差看起来
// 还不高（错误的结构也能对上），最后表现为"定位慢慢漂"。
//
// 关键设计：**高度过滤必须相对当前平台**，不能写绝对高度。
// 机器人站在 0.5 m 平台上时，绝对高度过滤会把整个平台结构切掉 -> 定位退化；
// 反过来说，站在地面时也不能把 0.5 m 以上的"上层结构"当成天花板删掉。
// 所以本模块把 platform_z 作为**输入**，由调用方从实时定位的 z 取，
// 并且当 platform_z 不可信（TF 缺失/时间戳过期）时由调用方**不要调用**，
// 而不是在这里猜一个默认值。
#ifndef RELOCALIZATION_CLOUD_FILTER__CLOUD_FILTER_HPP_
#define RELOCALIZATION_CLOUD_FILTER__CLOUD_FILTER_HPP_

#include <array>
#include <cstddef>
#include <string>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace nvwa
{
namespace relocalization
{

using PointT = pcl::PointXYZI;
using Cloud = pcl::PointCloud<PointT>;

/// 过滤参数。全部单位：米。
struct FilterParams
{
  /// 相对当前平台顶面的天花板高度；<= 0 表示**关闭**天花板过滤（会告警）。
  double ceiling_height_m = 0.0;
  /// 相对当前平台顶面向下的裁剪深度；<= 0 表示关闭。
  double floor_cut_m = 0.0;
  /// 自车半径：距离传感器原点小于该值的点视为机器人自身。
  double self_radius_m = 0.35;
  /// 体素下采样边长；<= 0 表示不降采样。
  double voxel_size_m = 0.0;
  /// 最大距离；<= 0 表示不限。
  double max_range_m = 0.0;
  /// 自车中心在**点云坐标系**中的位置。
  ///
  /// 点云在雷达自身坐标系时这是 (0,0,0)；一旦转到重力对齐的 odom/map 系，
  /// 自车就不再位于原点，此时必须由调用方用 TF 填入真实位置，
  /// 否则"去除自车"会删错地方（删掉场地、留下机器人自己）。
  std::array<double, 3> self_center{{0.0, 0.0, 0.0}};
};

/// 过滤统计。用于发布诊断与"这次配准到底看了多少点"的可解释性。
struct FilterStats
{
  std::size_t input_points = 0;
  std::size_t output_points = 0;
  std::size_t removed_non_finite = 0;
  std::size_t removed_self = 0;
  std::size_t removed_height = 0;
  std::size_t removed_range = 0;
  /// 天花板过滤是否真正生效（参数 <= 0 或平台高度不可信时为 false）。
  bool ceiling_filter_active = false;
  /// 因 platform_z 不可信而跳过高度过滤。
  bool platform_z_invalid = false;
};

/// 结果：过滤后的云 + 统计。cloud 为空也是合法结果（下游必须当"没观测"处理）。
struct FilterResult
{
  Cloud::Ptr cloud;
  FilterStats stats;
};

/// 判断 platform_z 是否可直接使用。
inline bool platformZUsable(double platform_z)
{
  // NaN/Inf 一律不可信；这里不设"合理范围"，因为场地可能有地下室或高台，
  // 范围检查属于场地配置的职责（field/field_geometry.yaml），不是本模块的。
  return platform_z == platform_z && platform_z < 1e9 && platform_z > -1e9;
}

/// 纯函数过滤：不碰 ROS、不碰 TF，方便单测与离线回放。
///
/// 处理顺序固定：非有限值 -> 自车 -> 高度 -> 距离 -> 体素。
/// 之所以体素放最后，是为了让"删了多少点"的统计对应到**物理原因**，
/// 而不是被降采样混在一起。
FilterResult filterCloud(const Cloud & input, const FilterParams & params, double platform_z);

/// 参数自检：返回空字符串表示没问题，否则返回人类可读的问题描述。
/// 供节点启动时拒绝明显配错的参数（例如把自车半径配成 5 m）。
std::string validateParams(const FilterParams & params);

}  // namespace relocalization
}  // namespace nvwa

#endif  // RELOCALIZATION_CLOUD_FILTER__CLOUD_FILTER_HPP_

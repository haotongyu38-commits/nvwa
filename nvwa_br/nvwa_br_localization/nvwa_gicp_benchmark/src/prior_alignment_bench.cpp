// A06 配准性能基准：先测，再优化。
//
// 任务书要求"先核实 663.9 ms 是完整配准还是单次迭代"，结论是完整 align()
// （9 次迭代，约 74 ms/次）。但**光知道这个没用**——要压到 P95 ≤ 250 ms，
// 得先知道时间花在"迭代次数"还是"每次迭代的规模"上。
//
// 本基准用真实先验点云（data/prior_maps/pcd/reality/full_map.pcd）测三件事：
//   1. 目标体素边长（target_leaf）对耗时的影响；
//   2. 按当前位姿裁剪局部先验子图（crop radius）对耗时的影响；
//   3. 源点云体素边长对耗时的影响。
//
// 源点云由**先验点云的局部窗口 + 已知误差变换 + 高斯噪声**合成，
// 这样配准有确定的正确答案，可以同时看耗时和精度（fitness）。
//
// 重要限制：这是**合成场景**。真实场地点云密度、遮挡、动态物体都不同，
// 这里的数据不能当作实机性能结论。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <small_gicp/pcl/pcl_point.hpp>
#include <small_gicp/pcl/pcl_registration.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <small_gicp/util/downsampling_omp.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>

namespace
{

using CloudXYZ = pcl::PointCloud<pcl::PointXYZ>;
using CloudCov = pcl::PointCloud<pcl::PointCovariance>;

double percentile(std::vector<double> values, double p)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const double idx = p * static_cast<double>(values.size() - 1);
  const auto lo = static_cast<std::size_t>(idx);
  const auto hi = std::min(lo + 1, values.size() - 1);
  const double w = idx - static_cast<double>(lo);
  return values[lo] * (1.0 - w) + values[hi] * w;
}

/// 以 center 为球心、radius 为半径裁剪（模拟"按当前位姿取局部先验子图"）
CloudXYZ::Ptr cropBall(const CloudXYZ & cloud, const Eigen::Vector3d & center, double radius)
{
  auto out = std::make_shared<CloudXYZ>();
  const double r2 = radius * radius;
  out->reserve(cloud.size() / 4);
  for (const auto & p : cloud.points) {
    const double dx = p.x - center.x();
    const double dy = p.y - center.y();
    const double dz = p.z - center.z();
    if (dx * dx + dy * dy + dz * dz <= r2) {
      out->push_back(p);
    }
  }
  return out;
}

struct Config
{
  std::string name;
  double target_leaf;
  double crop_radius;   // <= 0 表示不裁剪
  double source_leaf;
  int source_points;    // 源点云目标点数（从局部窗口里随机取）
};

struct Row
{
  std::string name;
  std::size_t target_points = 0;
  std::size_t source_points = 0;
  // 每帧四段耗时（P50）
  double downsample_ms = 0.0;
  double covariance_ms = 0.0;
  double kdtree_ms = 0.0;
  double align_ms = 0.0;
  double total_ms = 0.0;
  int iterations = 0;
  std::size_t inliers = 0;
  double fitness = 0.0;
  double trans_err_m = 0.0;
  double rot_err_deg = 0.0;
};

}  // namespace

int main(int argc, char ** argv)
{
  const std::string pcd_path =
    argc > 1 ? argv[1] : "data/prior_maps/pcd/reality/full_map.pcd";
  constexpr int kRuns = 12;          // 每档配置重复次数
  constexpr int kThreads = 4;
  constexpr int kNumNeighbors = 10;
  constexpr double kRobotX = 0.0;    // 合成"机器人在原点"
  constexpr double kRobotY = 0.0;

  auto raw = std::make_shared<CloudXYZ>();
  if (pcl::io::loadPCDFile(pcd_path, *raw) < 0 || raw->empty()) {
    std::fprintf(stderr, "无法读取先验点云: %s\n", pcd_path.c_str());
    return 2;
  }
  std::printf("先验点云: %s（%zu 点）\n", pcd_path.c_str(), raw->size());

  // ---- 合成源点云：取机器人附近的局部窗口，再施加已知误差 ----
  auto window = cropBall(*raw, {kRobotX, kRobotY, 0.0}, 12.0);
  std::printf("局部窗口(12 m): %zu 点\n\n", window->size());

  Eigen::Isometry3d gt_to_init = Eigen::Isometry3d::Identity();
  // 模拟"初值有偏差"：平移 0.25 m、绕 z 转 3°
  Eigen::Isometry3d error = Eigen::Isometry3d::Identity();
  error.translation() = Eigen::Vector3d(0.25, -0.15, 0.0);
  error.linear() = Eigen::AngleAxisd(3.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  // 规模扫描：预处理成本随源点云点数近似线性增长。
  // 上游 max_accumulated_points 默认 400000，所以必须看 400k 这一档。
  const std::vector<Config> configs = {
    {"源 2k   leaf=0.25", 0.25, 0.0, 0.25, 2000},
    {"源 20k  leaf=0.25", 0.25, 0.0, 0.25, 20000},
    {"源 50k  leaf=0.25", 0.25, 0.0, 0.25, 50000},
    {"源 100k leaf=0.25", 0.25, 0.0, 0.25, 100000},
    {"源 400k leaf=0.25", 0.25, 0.0, 0.25, 400000},
    {"源 400k leaf=0.25 + 裁剪 6m", 0.25, 6.0, 0.25, 400000},
    {"源 400k leaf=0.25 + 降采样 0.5", 0.25, 0.0, 0.50, 400000},
  };

  std::vector<Row> rows;
  for (const auto & cfg : configs) {
    Row row;
    row.name = cfg.name;

    // --- 目标点云（对应"启动时一次预处理，之后缓存"）---
    auto target_src = cfg.crop_radius > 0.0 ?
      cropBall(*raw, {kRobotX, kRobotY, 0.0}, cfg.crop_radius) : raw;
    const auto t_build0 = std::chrono::steady_clock::now();
    auto target = small_gicp::voxelgrid_sampling_omp<CloudXYZ, CloudCov>(
      *target_src, cfg.target_leaf, kThreads);
    if (!target || target->empty()) {
      std::printf("%-38s 目标为空，跳过\n", cfg.name.c_str());
      continue;
    }
    small_gicp::estimate_covariances_omp(*target, kNumNeighbors, kThreads);
    auto target_tree = std::make_shared<small_gicp::KdTree<CloudCov>>(
      target, small_gicp::KdTreeBuilderOMP(kThreads));
    const double target_build_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t_build0).count();
    row.target_points = target->size();

    // --- 源点云：局部窗口 + 误差 + 噪声 ---
    std::mt19937 rng(42);
    std::vector<std::size_t> idx(window->size());
    for (std::size_t i = 0; i < idx.size(); ++i) {
      idx[i] = i;
    }
    std::shuffle(idx.begin(), idx.end(), rng);
    const std::size_t take = std::min<std::size_t>(cfg.source_points, idx.size());

    auto source_raw = std::make_shared<CloudXYZ>();
    source_raw->reserve(take);
    std::normal_distribution<double> noise(0.0, 0.02);  // 2 cm 测距噪声
    for (std::size_t i = 0; i < take; ++i) {
      const auto & p = window->points[idx[i]];
      Eigen::Vector3d v(p.x, p.y, p.z);
      v = error * v;
      v.x() += noise(rng);
      v.y() += noise(rng);
      v.z() += noise(rng);
      source_raw->push_back(pcl::PointXYZ(
        static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())));
    }
    auto source = small_gicp::voxelgrid_sampling_omp<CloudXYZ, CloudCov>(
      *source_raw, cfg.source_leaf, kThreads);
    small_gicp::estimate_covariances_omp(*source, kNumNeighbors, kThreads);
    row.source_points = source->size();

    // --- 分层计时：每段单独重复，找出真正的瓶颈 ---
    // 上游 663.9 ms 的计时从体素降采样**之前**开始，所以它包含四段，
    // 只测 align() 会得到"配准很快"的错误结论。
    std::vector<double> t_down, t_cov, t_tree, t_align;
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>
    registration;
    registration.reduction.num_threads = kThreads;
    registration.rejector.max_dist_sq = 1.0;
    registration.optimizer.max_iterations = 20;

    // 真值：source = error * true，所以正确的 T_target_source = error.inverse()
    const Eigen::Isometry3d near_truth = error.inverse();

    for (int i = 0; i < kRuns; ++i) {
      auto t0 = std::chrono::steady_clock::now();
      auto s_down = small_gicp::voxelgrid_sampling_omp<CloudXYZ, CloudCov>(
        *source_raw, cfg.source_leaf, kThreads);
      t_down.push_back(std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count());

      t0 = std::chrono::steady_clock::now();
      small_gicp::estimate_covariances_omp(*s_down, kNumNeighbors, kThreads);
      t_cov.push_back(std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count());

      t0 = std::chrono::steady_clock::now();
      auto s_tree = std::make_shared<small_gicp::KdTree<CloudCov>>(
        s_down, small_gicp::KdTreeBuilderOMP(kThreads));
      t_tree.push_back(std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count());

      t0 = std::chrono::steady_clock::now();
      const auto result = registration.align(*target, *s_down, *target_tree, near_truth);
      t_align.push_back(std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count());

      if (i == kRuns - 1) {
        row.iterations = result.iterations;
        row.inliers = result.num_inliers;
        row.fitness = result.error;
        const Eigen::Isometry3d delta = error.inverse() * result.T_target_source;
        row.trans_err_m = delta.translation().norm();
        row.rot_err_deg = Eigen::AngleAxisd(delta.linear()).angle() * 180.0 / M_PI;
      }
    }
    row.downsample_ms = percentile(t_down, 0.50);
    row.covariance_ms = percentile(t_cov, 0.50);
    row.kdtree_ms = percentile(t_tree, 0.50);
    row.align_ms = percentile(t_align, 0.50);
    row.total_ms = row.downsample_ms + row.covariance_ms + row.kdtree_ms + row.align_ms;
    rows.push_back(row);

    std::printf(
      "%-34s tgt=%6zu src=%5zu | down=%6.1f cov=%6.1f tree=%6.1f align=%6.1f "
      "=> 合计 %6.1f ms | iters=%2d fit=%.4f | 误差 %.3f m / %.2f°\n",
      cfg.name.c_str(), row.target_points, row.source_points,
      row.downsample_ms, row.covariance_ms, row.kdtree_ms, row.align_ms,
      row.total_ms, row.iterations, row.fitness, row.trans_err_m, row.rot_err_deg);

  }

  std::printf("\n=== 结论（每帧四段，P50）===\n");
  if (!rows.empty()) {
    const auto best = std::min_element(
      rows.begin(), rows.end(), [](const Row & a, const Row & b) {return a.total_ms < b.total_ms;});
    std::printf(
      "最快: %s 合计 %.1f ms（down %.1f + cov %.1f + tree %.1f + align %.1f）\n",
      best->name.c_str(), best->total_ms, best->downsample_ms,
      best->covariance_ms, best->kdtree_ms, best->align_ms);
    std::printf("基线: %s 合计 %.1f ms（目标 ≤ 250 ms）\n",
      rows.front().name.c_str(), rows.front().total_ms);
  }
  std::printf(
    "注意：这是合成场景（先验点云局部窗口 + 已知误差），"
    "不能当作实机性能或精度结论。\n");
  return 0;
}

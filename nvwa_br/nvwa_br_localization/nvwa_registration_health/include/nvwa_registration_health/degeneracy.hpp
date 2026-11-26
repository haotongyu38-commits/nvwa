// GICP 退化检测（A06 / A53-F05）。
//
// 为什么需要单独一层：GICP 收敛、残差低，不代表位姿被**约束住了**。
// 场地里大片对称结构（长走廊、平台边缘、柱子阵列）会让信息矩阵在某个
// 方向上几乎没有特征值，那个方向上的解就是"随便漂"，而优化器照样报收敛。
//
// 判据用 small_gicp 的结果里现成的 6×6 信息矩阵 H（`RegistrationResult::H`），
// 它的切空间顺序是 **[rx, ry, rz, tx, ty, tz]**（见 small_gicp/util/lie.hpp
// 的 se3_exp 注释），不是常见的平移在前，写错会把轴标错。
//
// 本包是配准数学的唯一权威实现：矩阵分析、退化方向判断、协方差换算。
// Watchdog 负责时序与证据策略，HealthFusion 负责权威状态——
// 三者不重复实现同一套数学判据。
#ifndef NVWA_REGISTRATION_HEALTH__DEGENERACY_HPP_
#define NVWA_REGISTRATION_HEALTH__DEGENERACY_HPP_

#include <array>
#include <cstdint>
#include <string>

#include <Eigen/Geometry>

namespace nvwa
{
namespace registration
{

/// 自由度编号。低 3 位是旋转，高 3 位是平移，与 H 的切空间顺序一致。
enum class Dof : std::uint8_t
{
  RX = 0, RY = 1, RZ = 2, TX = 3, TY = 4, TZ = 5,
};

const char * toString(Dof dof);

struct DegeneracyParams
{
  /// 特征值绝对下限：低于它认为该方向完全没有约束。
  double min_abs_eigenvalue = 1e-6;
  /// 相对下限：λ_i / λ_max 低于它认为该方向约束过弱。
  double min_ratio = 1e-3;
  /// 内点数下限：太少说明配准本身没有依据。
  std::size_t min_inliers = 30;
  /// 条件数（λmax/λmin）超过它就报退化（兜底判据）。
  double max_condition_number = 1e6;
  /// 非对称容差，相对于 max|H_ij|。
  ///
  /// 信息矩阵由 J^T J 累加而来，理论上严格对称。**明显的**非对称说明
  /// 上游累加有 bug，或者传进来的根本不是信息矩阵。此时任何谱分析都没有意义。
  /// 取对称部分再分解是掩盖问题，不是解决问题，所以这里直接拒绝。
  double max_asymmetry_ratio = 1e-6;
  /// 负特征值容差，相对于 |λmax|。
  ///
  /// 半正定矩阵的特征值应当 ≥ 0，出现明显负值说明矩阵非法。
  /// 过去用 |λ| 做判据，会把 diag(-100, 100, ...) 这种非法矩阵看成
  /// "条件数 1、完全健康" —— 这是本条修掉的核心缺陷。
  double max_negative_ratio = 1e-9;
};

struct DegeneracyReport
{
  bool valid = false;         ///< H 是否可用（有限、对称、半正定、可分解）
  bool degenerate = false;    ///< 是否存在过弱/为零的自由度
  std::size_t inliers = 0;
  double condition_number = 0.0;
  std::array<double, 6> eigenvalues{};
  std::array<double, 6> ratio{};
  /// 有效秩：特征值高于绝对下限的自由度个数。6 = 满秩。
  std::size_t effective_rank = 0;
  /// 最小特征值（可能为负；负值同时体现在 reason = H_NOT_PSD 上）。
  double min_eigenvalue = 0.0;
  /// 位 i 置位表示第 i 个自由度退化
  std::uint8_t degenerate_mask = 0;
  /// 约束最弱的那个自由度（无退化时是最小特征值对应者）
  Dof weakest = Dof::RX;
  /// 退化平移方向的单位向量（在 target 系下）；无平移退化时为零
  Eigen::Vector3d weak_translation_dir = Eigen::Vector3d::Zero();
  /// 旋转块与平移块的**对角元**，单位分别是 rad^2 与 m^2。
  ///
  /// 为什么要单独给出：条件数把弧度平方和米平方混在一个数里，
  /// 两者的量纲根本不可比。把它当成"绝对退化标准"会得出错误结论——
  /// 一个只是旋转刚度天然偏小的健康矩阵，可能看起来条件数很糟。
  /// 这两个数组让调用方在**同一量纲内**做比较。
  std::array<double, 3> diagonal_rotation{};
  std::array<double, 3> diagonal_translation{};
  /// 人可读原因，直接进诊断
  const char * reason = "OK";
};

/// 分析信息矩阵。纯函数，可离线回放 rosbag 复用。
///
/// 注意：结果只说明"哪些自由度约束不够"。
/// 它**不**给出定位精度 —— H 到协方差的换算见 covariance.hpp，
/// 且那只在特定假设下是局部近似，不是标定过的真值精度。
DegeneracyReport analyzeDegeneracy(
  const Eigen::Matrix<double, 6, 6> & H,
  std::size_t inliers,
  const DegeneracyParams & params = {});

/// 给日志/诊断用的可读描述，例如 "DEGENERATE(TY,TZ)"。
std::string describe(const DegeneracyReport & report);

}  // namespace registration
}  // namespace nvwa

#endif  // NVWA_REGISTRATION_HEALTH__DEGENERACY_HPP_

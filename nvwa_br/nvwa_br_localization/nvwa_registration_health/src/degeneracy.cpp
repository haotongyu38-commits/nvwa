#include "nvwa_registration_health/degeneracy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <Eigen/Eigenvalues>

namespace nvwa
{
namespace registration
{

const char * toString(Dof dof)
{
  switch (dof) {
    case Dof::RX: return "RX";
    case Dof::RY: return "RY";
    case Dof::RZ: return "RZ";
    case Dof::TX: return "TX";
    case Dof::TY: return "TY";
    case Dof::TZ: return "TZ";
  }
  return "UNKNOWN";
}

DegeneracyReport analyzeDegeneracy(
  const Eigen::Matrix<double, 6, 6> & H,
  std::size_t inliers,
  const DegeneracyParams & params)
{
  DegeneracyReport r;
  r.inliers = inliers;

  if (!H.allFinite()) {
    r.valid = false;
    r.degenerate = true;
    r.reason = "H_NOT_FINITE";
    return r;
  }
  if (inliers < params.min_inliers) {
    // 内点太少时 H 的谱没有统计意义，直接判不可用，不要拿它去算条件数
    r.valid = false;
    r.degenerate = true;
    r.reason = "TOO_FEW_INLIERS";
    return r;
  }

  // H 理论上对称半正定；上游累加误差可能带来微小非对称，取对称部分再分解
  const Eigen::Matrix<double, 6, 6> sym = 0.5 * (H + H.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(sym);
  if (solver.info() != Eigen::Success) {
    r.valid = false;
    r.degenerate = true;
    r.reason = "EIGEN_FAILED";
    return r;
  }

  r.valid = true;
  const auto & evals = solver.eigenvalues();   // 升序
  const auto & evecs = solver.eigenvectors();

  double max_abs = 0.0;
  for (int i = 0; i < 6; ++i) {
    r.eigenvalues[static_cast<std::size_t>(i)] = evals(i);
    max_abs = std::max(max_abs, std::abs(evals(i)));
  }

  const double min_abs = std::abs(evals(0));
  r.condition_number = (min_abs > 0.0) ?
    max_abs / min_abs : std::numeric_limits<double>::infinity();

  std::uint8_t mask = 0;
  for (int i = 0; i < 6; ++i) {
    const double abs_i = std::abs(evals(i));
    const double ratio = (max_abs > 0.0) ? abs_i / max_abs : 0.0;
    r.ratio[static_cast<std::size_t>(i)] = ratio;
    if (abs_i <= params.min_abs_eigenvalue || ratio < params.min_ratio) {
      // i 是**特征值排序序号**，不是自由度序号。特征向量在哪个坐标轴上
      // 分量最大，才说明退化的是那个自由度。直接把 1<<i 当自由度会标错轴。
      Eigen::Index dof = 0;
      evecs.col(i).cwiseAbs().maxCoeff(&dof);
      mask = static_cast<std::uint8_t>(mask | (1u << dof));
    }
  }

  r.weakest = static_cast<Dof>(0);
  // 物理解释：把最弱的方向投影到"哪个坐标轴分量为主"
  // evecs.col(0) 是 6 维切向量，不是 3 维
  const Eigen::Matrix<double, 6, 1> weakest_vec = evecs.col(0);
  if (mask != 0) {
    r.degenerate = true;
    r.degenerate_mask = mask;
    r.reason = "DEGENERATE";
  } else if (r.condition_number > params.max_condition_number) {
    r.degenerate = true;
    r.reason = "ILL_CONDITIONED";
  } else {
    r.reason = "OK";
  }

  // 最弱方向如果主要是平移分量（H 的 3..5），给出 target 系下的方向
  if (weakest_vec.tail<3>().norm() > 0.5) {
    r.weak_translation_dir = weakest_vec.tail<3>().normalized();
  }
  // weakest 标注：取特征值最小的那个自由度的最大分量索引
  {
    Eigen::Index idx = 0;
    weakest_vec.cwiseAbs().maxCoeff(&idx);
    r.weakest = static_cast<Dof>(idx);
  }
  return r;
}

std::string describe(const DegeneracyReport & report)
{
  if (!report.valid) {
    return std::string("INVALID(") + report.reason + ")";
  }
  if (!report.degenerate) {
    return "OK";
  }
  std::string out = "DEGENERATE[";
  bool first = true;
  for (int i = 0; i < 6; ++i) {
    if (report.degenerate_mask & (1u << i)) {
      if (!first) {
        out += ",";
      }
      out += toString(static_cast<Dof>(i));
      first = false;
    }
  }
  out += "]";
  return out;
}

}  // namespace registration
}  // namespace nvwa

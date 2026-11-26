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

namespace
{
bool paramsAreSane(const DegeneracyParams & p)
{
  // 非法阈值会让判据失去意义（例如负的 min_abs_eigenvalue 等于永不触发）。
  // 与其悄悄算出一个"看起来正常"的结果，不如明确报参数错误。
  return p.min_abs_eigenvalue >= 0.0 &&
         std::isfinite(p.min_abs_eigenvalue) &&
         p.min_ratio >= 0.0 && p.min_ratio <= 1.0 &&
         std::isfinite(p.min_ratio) &&
         p.max_condition_number >= 1.0 &&
         std::isfinite(p.max_condition_number) &&
         p.max_asymmetry_ratio >= 0.0 &&
         std::isfinite(p.max_asymmetry_ratio) &&
         p.max_negative_ratio >= 0.0 &&
         std::isfinite(p.max_negative_ratio);
}

DegeneracyReport invalidReport(std::size_t inliers, const char * reason)
{
  DegeneracyReport r;
  r.inliers = inliers;
  r.valid = false;
  r.degenerate = true;
  r.reason = reason;
  return r;
}
}  // namespace

DegeneracyReport analyzeDegeneracy(
  const Eigen::Matrix<double, 6, 6> & H,
  std::size_t inliers,
  const DegeneracyParams & params)
{
  if (!paramsAreSane(params)) {
    return invalidReport(inliers, "BAD_DEGENERACY_PARAMS");
  }
  if (!H.allFinite()) {
    return invalidReport(inliers, "H_NOT_FINITE");
  }
  if (inliers < params.min_inliers) {
    // 内点太少时 H 的谱没有统计意义，直接判不可用，不要拿它去算条件数
    return invalidReport(inliers, "TOO_FEW_INLIERS");
  }

  double max_abs_entry = 0.0;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      max_abs_entry = std::max(max_abs_entry, std::abs(H(r, c)));
    }
  }

  // 非对称检查：信息矩阵由 J^T J 累加而成，理论上严格对称。
  //
  // 取对称部分再分解属于**掩盖**，不是修复：一个真正非对称的矩阵，
  // 它的谱根本不代表任何约束，算出来的条件数再漂亮也没有意义。
  // 上游累加误差在 1e-16 量级，用相对容差放行；明显非对称的直接拒绝。
  const Eigen::Matrix<double, 6, 6> asym = H - H.transpose();
  const double max_asymmetry = asym.cwiseAbs().maxCoeff();
  if (max_abs_entry > 0.0 &&
    max_asymmetry > params.max_asymmetry_ratio * max_abs_entry)
  {
    return invalidReport(inliers, "H_ASYMMETRIC");
  }

  const Eigen::Matrix<double, 6, 6> sym = 0.5 * (H + H.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(sym);
  if (solver.info() != Eigen::Success) {
    return invalidReport(inliers, "EIGEN_FAILED");
  }

  const auto & evals = solver.eigenvalues();      // 升序
  const auto & evecs = solver.eigenvectors();

  double max_ev = 0.0;
  for (int i = 0; i < 6; ++i) {
    max_ev = std::max(max_ev, evals(i));
  }
  const double scale = std::max(max_ev, 0.0);

  // 负特征值检查。
  //
  // 半正定矩阵不该有负特征值。过去用 |λ| 做判据，会把
  // diag(-100, 100, 100, 100, 100, 100) 看成"条件数 1、满秩、完全健康"——
  // 而它根本不是合法的信息矩阵，任何基于它的位姿都不可信。
  // 这里按 |λmax| 的相对容差拒绝明显负值，只放过数值噪声级别的小负值。
  double min_ev = 0.0;
  for (int i = 0; i < 6; ++i) {
    min_ev = std::min(min_ev, evals(i));
  }
  const double neg_tolerance = params.max_negative_ratio * std::max(scale, 1.0);
  if (min_ev < -neg_tolerance) {
    DegeneracyReport r = invalidReport(inliers, "H_NOT_PSD");
    r.min_eigenvalue = min_ev;
    r.condition_number = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 6; ++i) {
      r.eigenvalues[static_cast<std::size_t>(i)] = evals(i);
    }
    return r;
  }

  DegeneracyReport r;
  r.valid = true;
  r.inliers = inliers;
  r.min_eigenvalue = min_ev;
  r.diagonal_rotation = {{H(0, 0), H(1, 1), H(2, 2)}};
  r.diagonal_translation = {{H(3, 3), H(4, 4), H(5, 5)}};

  // 判据只看非负部分：负值已在上一步整体拒绝，微小负噪声按 0 处理。
  std::array<double, 6> positive{};
  for (int i = 0; i < 6; ++i) {
    positive[static_cast<std::size_t>(i)] = std::max(evals(i), 0.0);
    r.eigenvalues[static_cast<std::size_t>(i)] = evals(i);
  }
  const double max_pos = std::max(scale, 0.0);

  r.condition_number = (positive[0] > 0.0) ?
    max_pos / positive[0] : std::numeric_limits<double>::infinity();

  std::uint8_t mask = 0;
  std::size_t rank = 0;
  for (int i = 0; i < 6; ++i) {
    const double val = positive[static_cast<std::size_t>(i)];
    const double ratio = (max_pos > 0.0) ? val / max_pos : 0.0;
    r.ratio[static_cast<std::size_t>(i)] = ratio;
    if (val > params.min_abs_eigenvalue) {
      ++rank;
    }
    if (val <= params.min_abs_eigenvalue || ratio < params.min_ratio) {
      // i 是**特征值排序序号**，不是自由度序号。特征向量在哪个坐标轴上
      // 分量最大，才说明退化的是那个自由度。直接把 1<<i 当自由度会标错轴。
      Eigen::Index dof = 0;
      evecs.col(i).cwiseAbs().maxCoeff(&dof);
      mask = static_cast<std::uint8_t>(mask | (1u << dof));
    }
  }
  r.effective_rank = rank;

  r.weakest = static_cast<Dof>(0);
  const Eigen::Matrix<double, 6, 1> weakest_vec = evecs.col(0);
  if (mask != 0) {
    r.degenerate = true;
    r.degenerate_mask = mask;
    r.reason = "DEGENERATE";
  } else if (r.condition_number > params.max_condition_number) {
    // 条件数是**兜底**判据，不是绝对标准：它把 rad^2 与 m^2 混在一起算，
    // 量纲不可比。真正的判据是上面的逐自由度 ratio，以及调用方在
    // diagonal_rotation / diagonal_translation 内做的同量纲比较。
    r.degenerate = true;
    r.reason = "ILL_CONDITIONED";
  } else {
    r.reason = "OK";
  }

  // 最弱方向如果主要是平移分量（H 的 3..5），给出 target 系下的方向
  if (weakest_vec.tail<3>().norm() > 0.5) {
    r.weak_translation_dir = weakest_vec.tail<3>().normalized();
  }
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

// 平面 logo 的 PnP 位姿与距离估计。
//
// 为什么不用 SOLVEPNP_IPPE_SQUARE
// ------------------------------
// IPPE_SQUARE 的前提是"四个共面点构成正方形、边长已知、顺序固定"。不规则图案
// 的关键点既不共正方形、也不是四个。硬套它得到的是一个**稳定但错误**的位姿
// （典型表现：yaw 与真实朝向差 90°，且随视角漂移）。
//
// 这里用 `SOLVEPNP_IPPE`（任意共面点集）+ `solvePnPGeneric` 取多解：
//   1) 先用 `solvePnPRansac(EPNP)` 剔外点 —— EPnP 对共面点集稳定，适合做粗解；
//   2) 再用 `solvePnPGeneric(IPPE)` 在**内点**上求平面解，得到 1–2 个候选；
//   3) 平面位姿本身存在**二义性**（镜像解），若两个候选的重投影误差接近到无法
//      区分，就报 `PLANAR_AMBIGUOUS`（UNKNOWN），而不是随手挑第一个。
//
// "数学上能解" ≠ "测量可靠"。以下每一条都可能让结果不可用，且都给出原因码：
//   点数不足 / 近共线 / 覆盖度过低 / RANSAC 内点不足 / 重投影超限 / 正深度不成立 /
//   相邻帧跳变过大 / 平面二义性。任何一条不满足 → valid=false，**不回退 bbox 四角**。
//
// 距离的口径
// ----------
// 三个量都输出，且**含义写死在这里**，不允许调用方自行解释：
//   * `t_z_m`      ：参考点在相机系下的 z（沿光轴的前向深度）
//   * `range_m`    ：相机光心到参考点的**直线距离**（= |t|，含横向分量）
//   * base 前向距离：本模块不输出 —— 它需要 camera→base_link 外参，
//                    由节点层用 TF/配置换算，避免把两种系混在一个数里。
#pragma once

#include <limits>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "meic_vision_servo/geometry.hpp"

namespace meic_vision_servo
{
  struct PosePnpConfig
  {
    int min_points = 4;
    int min_inliers = 4;
    double max_rms_px = 3.0;
    double min_coverage = 0.15;
    double min_planarity = 0.05;
    double max_jump_m = 0.30;
    double max_jump_deg = 20.0;
    double ambiguity_margin_px = 0.5;
    double ambiguity_range_tolerance_m = 0.01;
    double ambiguity_range_relative = 0.0;
    double min_depth_m = 0.05;
    int ransac_iterations = 100;
    double ransac_reprojection_px = 3.0;
    double ransac_confidence = 0.99;
  };

  struct PnpResult
  {
    bool valid = false;
    std::string reason;

    cv::Vec3d rvec{0.0, 0.0, 0.0};
    cv::Vec3d tvec{0.0, 0.0, 0.0};
    // rvec/tvec 只在求解器真的产出过候选时才有效。默认的 (0,0,0) 是有限值，
    // 用它反投会得到一堆看似真实、其实毫无意义的残差 —— 必须靠这个标志区分。
    bool has_candidate_pose = false;

    bool tilt_ambiguous = false;
    double range_spread_m = std::numeric_limits<double>::quiet_NaN();

    double rms_px = std::numeric_limits<double>::quiet_NaN();
    double t_z_m = std::numeric_limits<double>::quiet_NaN();
    double range_m = std::numeric_limits<double>::quiet_NaN();
    double yaw_rad = std::numeric_limits<double>::quiet_NaN();
    double coverage = std::numeric_limits<double>::quiet_NaN();
    double planarity = std::numeric_limits<double>::quiet_NaN();

    int used = 0;
    int inliers = 0;
    int solutions = 0;
  };

  PnpResult solve_logo_pnp_planar(
      const std::vector<Point2> &image_px, const std::vector<cv::Point3f> &object_m,
      const cv::Point3f &reference, const Intrinsics &intrinsics, const cv::Mat &dist_coeffs,
      const PosePnpConfig &config, const PnpResult *previous = nullptr);
} // namespace meic_vision_servo

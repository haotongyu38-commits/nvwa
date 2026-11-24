// 标定的**纯计算**部分：内参校验、外参解算、色度阈值建议。
//
// 为什么算法要放在 common 而不是脚本里
// ------------------------------------
// 标定脚本必须接 ROS 和相机，但它真正算的东西（平均旋转、阈值分位数、混淆矩阵）
// **不依赖 ROS**。把这部分抽出来有三个直接好处：
//
// 1. 能在没有相机、没有 ROS 的机器上单测；
// 2. 赛场上"标定结果可疑"时，可以把同一段数据离线重算，不必再摆一次板；
// 3. 脚本只负责"取数据 + 打印 YAML 片段"，出错面小得多。
//
// 三件标定分别解决什么
// --------------------
// * 内参 intrinsics：像素 <-> 归一化相机坐标的映射      -> 写回 camera.*.intrinsics
// * 外参 extrinsics：头部相机 <-> 底盘 base_link        -> 写回 extrinsics.head_camera_to_base
// * 色度 color：什么算红、什么算蓝、什么算"半红半蓝"    -> 写回 camera.chromaticity
//
// [WARN] 写回之后一定要重跑 --selftest 与 --profile，因为配置与规则的一致性、
// 以及 20 Hz 预算都会被这些数直接影响。
#pragma once

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "nvwa_facts/color.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::facts
{
namespace calibration
{
// ---------------------------------------------------------------------------
// 内参
// ---------------------------------------------------------------------------
struct IntrinsicsResult {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  int width = 0;
  int height = 0;
  std::vector<double> dist;
  double rms_px = 0.0;
  int n_views = 0;

  bool ok() const;
  std::string to_yaml_fragment() const;
  std::string compare_with_reported(
    double reported_fx, double reported_cx, double reported_cy) const;
};

std::pair<bool, std::string> check_intrinsics_sane(double fx, double fy, int width, int height);

// ---------------------------------------------------------------------------
// 外参
// ---------------------------------------------------------------------------
struct ExtrinsicsResult {
  Vec3 translation;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  double rms_m = 0.0;
  int n_samples = 0;
  double rotation_spread_deg = 0.0;

  bool ok() const;
  Pose3 as_pose() const;
  std::string to_yaml_fragment() const;
  std::string height_check(std::optional<double> expected_z = std::nullopt) const;
};

ExtrinsicsResult solve_camera_to_base(
  const std::vector<Pose3> & board_poses_in_camera,
  std::optional<Pose3> board_pose_in_base = std::nullopt);

double rotation_angle_between(const Matrix3 & left, const Matrix3 & right);

Vec3 rotation_inverse_apply(const Matrix3 & rotation, const Vec3 & vector);

// ---------------------------------------------------------------------------
// 色度阈值
// ---------------------------------------------------------------------------
struct ChromaticitySuggestion {
  double red_r_min = 0.0;
  double red_r_minus_g_min = 0.0;
  double blue_b_min = 0.0;
  double blue_b_minus_r_min = 0.0;
  int red_samples = 0;
  int blue_samples = 0;
  double separation = 0.0;

  std::string to_yaml_fragment() const;
  bool ok() const;
};

struct ConfusionReport {
  int red_hit = 0;
  int red_miss = 0;
  int blue_hit = 0;
  int blue_miss = 0;
  int background_false = 0;
  int background_total = 0;

  double red_recall() const;
  double blue_recall() const;
  double background_false_rate() const;
  std::string report() const;
};

ChromaticitySuggestion suggest_chromaticity(
  const std::vector<color::Rgb> & red_pixels, const std::vector<color::Rgb> & blue_pixels,
  double margin = 0.02, double percentile = 5.0);

ConfusionReport evaluate_thresholds(
  const ChromaticitySuggestion & thresholds, const std::vector<color::Rgb> & red_pixels,
  const std::vector<color::Rgb> & blue_pixels,
  const std::vector<color::Rgb> & background_pixels = {}, int min_sum = 60);

struct FaceDominance {
  std::vector<double> red_ratios;
  std::vector<double> blue_ratios;
  double margin_red = 0.0;
  double mid = 0.0;
};

FaceDominance face_dominance_samples(
  const std::vector<std::vector<color::Rgb>> & pixels_by_face);

Pose3 board_pose_from_rvec_tvec(const std::array<double, 3> & rvec, const Vec3 & tvec);

struct Dispersion {
  double mean = 0.0;
  double std = 0.0;
  double min = 0.0;
  double max = 0.0;
};

Dispersion summarize_dispersion(const std::vector<double> & values);

double diagonal_of_intrinsics(double fx, double fy);
}  // namespace calibration
}  // namespace nvwa::facts

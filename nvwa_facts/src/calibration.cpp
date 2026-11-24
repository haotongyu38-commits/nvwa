#include "nvwa_facts/calibration.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numeric>
#include <sstream>

#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/tf.hpp"

namespace nvwa::facts
{
namespace calibration
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

double degrees(double radians)
{
  return radians * 180.0 / kPi;
}

std::string round_fixed(double value, int decimals)
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
  return buffer;
}

double median_of(std::vector<double> values)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2;
  if (values.size() % 2 == 1) {
    return values[middle];
  }
  return (values[middle - 1] + values[middle]) / 2.0;
}

double percentile_of(std::vector<double> values, double percentile)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  if (values.size() == 1) {
    return values[0];
  }
  const double position = static_cast<double>(values.size() - 1) * percentile / 100.0;
  const double floored = std::floor(position);
  const std::size_t lower = static_cast<std::size_t>(floored);
  if (lower + 1 >= values.size()) {
    return values.back();
  }
  const double fraction = position - floored;
  return values[lower] + fraction * (values[lower + 1] - values[lower]);
}

int classify_with(const ChromaticitySuggestion & thresholds, const color::Rgb & rgb, int min_sum)
{
  const int total = rgb[0] + rgb[1] + rgb[2];
  if (total < min_sum) {
    return 0;
  }
  const double denominator = static_cast<double>(total);
  const double r = static_cast<double>(rgb[0]) / denominator;
  const double g = static_cast<double>(rgb[1]) / denominator;
  const double b = static_cast<double>(rgb[2]) / denominator;
  if (r >= thresholds.red_r_min && (r - g) >= thresholds.red_r_minus_g_min) {
    return 1;
  }
  if (b >= thresholds.blue_b_min && (b - r) >= thresholds.blue_b_minus_r_min) {
    return 2;
  }
  return 0;
}

tf::Transform pose_to_transform(const Pose3 & pose)
{
  return tf::Transform::from_rpy(pose.position, pose.roll, pose.pitch, pose.yaw);
}
}  // namespace

// ---------------------------------------------------------------------------
// 内参
// ---------------------------------------------------------------------------
bool IntrinsicsResult::ok() const
{
  return rms_px <= 0.5 && n_views >= 8;
}

std::string IntrinsicsResult::to_yaml_fragment() const
{
  std::string text = "  intrinsics:\n";
  text += "    fx: " + round_fixed(fx, 2) + "\n";
  text += "    fy: " + round_fixed(fy, 2) + "\n";
  text += "    cx: " + round_fixed(cx, 2) + "\n";
  text += "    cy: " + round_fixed(cy, 2) + "\n";
  text += "    width: " + std::to_string(width) + "\n";
  text += "    height: " + std::to_string(height) + "\n";
  return text;
}

std::string IntrinsicsResult::compare_with_reported(
  double reported_fx, double reported_cx, double reported_cy) const
{
  if (reported_fx <= 0.0) {
    return "驱动未提供 camera_info，无法交叉检查";
  }
  const double delta_fx = std::abs(fx - reported_fx) / reported_fx * 100.0;
  const double delta_cx = std::abs(cx - reported_cx);
  const double delta_cy = std::abs(cy - reported_cy);
  const bool consistent = delta_fx <= 5.0 && std::max(delta_cx, delta_cy) <= 5.0;
  const char * verdict = consistent ? "一致" : "**不一致，先检查分辨率与是否用错相机**";
  return "fx 实测 " + round_fixed(fx, 1) + " vs 报值 " + round_fixed(reported_fx, 1) + "（差 " +
         round_fixed(delta_fx, 1) + "%）；主点差 (" + round_fixed(delta_cx, 1) + ", " +
         round_fixed(delta_cy, 1) + ") px -> " + verdict;
}

std::pair<bool, std::string> check_intrinsics_sane(double fx, double fy, int width, int height)
{
  (void)height;  // 高度只用于打印，不参与判据（判据与宽高比无关）
  if (fx <= 0.0 || fy <= 0.0) {
    return {false, "fx/fy 必须为正"};
  }
  if (std::abs(fx - fy) / std::max(fx, fy) > 0.10) {
    // 方形像素相机的 fx 与 fy 应基本相等；差 10% 以上通常是把行/列填反了，
    // 后果是纵向尺度和横向尺度系统性不等，方件会被量成长方形。
    return {false,
      "fx(" + round_fixed(fx, 1) + ") 与 fy(" + round_fixed(fy, 1) +
      ") 相差过大：方形像素相机应基本相等，检查是否填错行"};
  }
  const double ratio = fx / static_cast<double>(std::max(width, 1));
  // 常见水平视场 60-90 度 -> f/W 约在 0.35-1.20 之间
  if (!(ratio >= 0.35 && ratio <= 1.20)) {
    return {false,
      "f/W = " + round_fixed(ratio, 2) + " 超出常见范围 [0.35, 1.20]：内参与分辨率很可能不匹配"};
  }
  return {true, "f/W = " + round_fixed(ratio, 2) + "（常见范围 0.35-1.20）"};
}

// ---------------------------------------------------------------------------
// 外参
// ---------------------------------------------------------------------------
bool ExtrinsicsResult::ok() const
{
  return rms_m <= 0.005 && rotation_spread_deg <= 1.0 && n_samples >= 5;
}

Pose3 ExtrinsicsResult::as_pose() const
{
  return Pose3(translation, roll, pitch, yaw, "base_link");
}

std::string ExtrinsicsResult::to_yaml_fragment() const
{
  std::string text = "  head_camera_to_base:\n";
  text += "    translation: [" + round_fixed(translation.x, 4) + ", " +
          round_fixed(translation.y, 4) + ", " + round_fixed(translation.z, 4) + "]\n";
  text += "    rpy: [" + round_fixed(roll, 6) + ", " + round_fixed(pitch, 6) + ", " +
          round_fixed(yaw, 6) + "]\n";
  return text;
}

std::string ExtrinsicsResult::height_check(std::optional<double> expected_z) const
{
  if (!expected_z.has_value()) {
    return "相机光心高于底盘原点 " + round_fixed(translation.z, 3) + " m（建议与卷尺量测比对）";
  }
  const double delta = std::abs(translation.z - *expected_z);
  const char * verdict = delta <= 0.03 ? "一致" : "**偏差 >30 mm，检查安装或量测基准**";
  return "相机高度 " + round_fixed(translation.z, 3) + " m vs 量测 " + round_fixed(*expected_z, 3) +
         " m（差 " + round_fixed(delta * 1000.0, 0) + " mm）-> " + verdict;
}

ExtrinsicsResult solve_camera_to_base(
  const std::vector<Pose3> & board_poses_in_camera, std::optional<Pose3> board_pose_in_base)
{
  if (board_poses_in_camera.empty()) {
    ExtrinsicsResult empty;
    empty.rms_m = std::numeric_limits<double>::infinity();
    empty.rotation_spread_deg = std::numeric_limits<double>::infinity();
    empty.n_samples = 0;
    return empty;
  }

  const Pose3 board_in_base = board_pose_in_base.has_value()
    ? *board_pose_in_base
    : Pose3(Vec3(0.0, 0.0, 0.0), 0.0, 0.0, 0.0, "base_link");
  const tf::Transform board_transform = pose_to_transform(board_in_base);

  std::vector<Matrix3> rotations;
  std::array<std::vector<double>, 3> translation_components;
  rotations.reserve(board_poses_in_camera.size());
  for (const Pose3 & pose : board_poses_in_camera) {
    // base<-camera = (base<-board) 复合 (board<-camera)
    const tf::Transform base_to_camera =
      board_transform.compose(pose_to_transform(pose).inverse());
    rotations.push_back(base_to_camera.rotation);
    translation_components[0].push_back(base_to_camera.translation.x);
    translation_components[1].push_back(base_to_camera.translation.y);
    translation_components[2].push_back(base_to_camera.translation.z);
  }

  // --- 平移：逐轴中位数（比均值抗单帧跳变）---
  const Vec3 translation{
    median_of(translation_components[0]), median_of(translation_components[1]),
    median_of(translation_components[2])};

  // --- 旋转：矩阵求和后投影回最近的旋转矩阵 ---
  Matrix3 rotation_sum{};
  for (const Matrix3 & rotation : rotations) {
    for (std::size_t row = 0; row < 3; ++row) {
      for (std::size_t column = 0; column < 3; ++column) {
        rotation_sum[row][column] += rotation[row][column];
      }
    }
  }
  const Matrix3 rotation = geometry::nearest_rotation(rotation_sum);
  const std::array<double, 3> rpy = tf::rpy_from_matrix(rotation);

  // --- 自检 1：逐帧平移离散度 ---
  double squared = 0.0;
  for (std::size_t index = 0; index < rotations.size(); ++index) {
    const Vec3 sample{
      translation_components[0][index], translation_components[1][index],
      translation_components[2][index]};
    const double deviation = (sample - translation).norm();
    squared += deviation * deviation;
  }
  const double rms =
    std::sqrt(squared / static_cast<double>(rotations.size()));

  // --- 自检 2：逐帧旋转相对均值旋转的最大角偏差 ---
  // 板子没动、内参正确时这堆旋转必须几乎一致；偏大说明内参错、板被碰了，
  // 或某帧 PnP 解岔了。注意：不能在这里检查"相机 z 轴是否朝上" ——
  // 前视相机的光轴本来就大致水平，那样的判据对前视相机恒为 90 度，是假指标。
  double spread = 0.0;
  for (const Matrix3 & sample : rotations) {
    spread = std::max(spread, rotation_angle_between(rotation, sample));
  }

  ExtrinsicsResult result;
  result.translation = translation;
  result.roll = rpy[0];
  result.pitch = rpy[1];
  result.yaw = rpy[2];
  result.rms_m = rms;
  result.n_samples = static_cast<int>(board_poses_in_camera.size());
  result.rotation_spread_deg = spread;
  return result;
}

double rotation_angle_between(const Matrix3 & left, const Matrix3 & right)
{
  // trace(left^T * right) = sum_ik left[k][i] * right[k][i]（逐元素内积）。
  // 写成 trace(left*right) 会得到完全不同的数（两个旋转矩阵的 trace(A^2) 与 trace 无关），
  // 表现为"完全一致的多帧标定却报 100 度以上的旋转离散"。
  double trace = 0.0;
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      trace += left[row][column] * right[row][column];
    }
  }
  const double cosine = std::max(-1.0, std::min(1.0, (trace - 1.0) / 2.0));
  return degrees(std::acos(cosine));
}

Vec3 rotation_inverse_apply(const Matrix3 & rotation, const Vec3 & vector)
{
  return Vec3(
    rotation[0][0] * vector.x + rotation[1][0] * vector.y + rotation[2][0] * vector.z,
    rotation[0][1] * vector.x + rotation[1][1] * vector.y + rotation[2][1] * vector.z,
    rotation[0][2] * vector.x + rotation[1][2] * vector.y + rotation[2][2] * vector.z);
}

// ---------------------------------------------------------------------------
// 色度阈值
// ---------------------------------------------------------------------------
std::string ChromaticitySuggestion::to_yaml_fragment() const
{
  std::string text = "  chromaticity:\n";
  text += "    red:  {r_min: " + round_fixed(red_r_min, 3) +
          ", r_minus_g_min: " + round_fixed(red_r_minus_g_min, 3) + "}\n";
  text += "    blue: {b_min: " + round_fixed(blue_b_min, 3) +
          ", b_minus_r_min: " + round_fixed(blue_b_minus_r_min, 3) + "}\n";
  return text;
}

bool ChromaticitySuggestion::ok() const
{
  return red_samples >= 50 && blue_samples >= 50 && separation >= 0.05;
}

double ConfusionReport::red_recall() const
{
  return static_cast<double>(red_hit) / static_cast<double>(std::max(1, red_hit + red_miss));
}

double ConfusionReport::blue_recall() const
{
  return static_cast<double>(blue_hit) / static_cast<double>(std::max(1, blue_hit + blue_miss));
}

double ConfusionReport::background_false_rate() const
{
  return static_cast<double>(background_false) /
         static_cast<double>(std::max(1, background_total));
}

std::string ConfusionReport::report() const
{
  return "红召回 " + round_fixed(red_recall() * 100.0, 1) + "%  蓝召回 " +
         round_fixed(blue_recall() * 100.0, 1) + "%  背景误判 " +
         round_fixed(background_false_rate() * 100.0, 2) + "%";
}

ChromaticitySuggestion suggest_chromaticity(
  const std::vector<color::Rgb> & red_pixels, const std::vector<color::Rgb> & blue_pixels,
  double margin, double percentile)
{
  std::vector<color::Chromaticity> red_chroma_list;
  std::vector<color::Chromaticity> blue_chroma_list;
  for (const color::Rgb & rgb : red_pixels) {
    const std::optional<color::Chromaticity> chroma = color::Chromaticity::from_rgb(rgb);
    if (chroma.has_value()) {
      red_chroma_list.push_back(*chroma);
    }
  }
  for (const color::Rgb & rgb : blue_pixels) {
    const std::optional<color::Chromaticity> chroma = color::Chromaticity::from_rgb(rgb);
    if (chroma.has_value()) {
      blue_chroma_list.push_back(*chroma);
    }
  }

  std::vector<double> red_r;
  std::vector<double> red_r_minus_g;
  std::vector<double> blue_b;
  std::vector<double> blue_b_minus_r;
  for (const color::Chromaticity & chroma : red_chroma_list) {
    red_r.push_back(chroma.r);
    red_r_minus_g.push_back(chroma.r - chroma.g);
  }
  for (const color::Chromaticity & chroma : blue_chroma_list) {
    blue_b.push_back(chroma.b);
    blue_b_minus_r.push_back(chroma.b - chroma.r);
  }

  // 用低分位数减余量作下限：个别反光/阴影像素会把 min 拉到毫无意义的极端值。
  const auto low = [margin, percentile](const std::vector<double> & values) {
      if (values.empty()) {
        return 0.0;
      }
      return percentile_of(values, percentile) - margin;
    };

  ChromaticitySuggestion suggestion;
  suggestion.red_r_min = std::max(0.0, low(red_r));
  suggestion.red_r_minus_g_min = std::max(0.0, low(red_r_minus_g));
  suggestion.blue_b_min = std::max(0.0, low(blue_b));
  suggestion.blue_b_minus_r_min = std::max(0.0, low(blue_b_minus_r));
  suggestion.red_samples = static_cast<int>(red_chroma_list.size());
  suggestion.blue_samples = static_cast<int>(blue_chroma_list.size());
  if (!red_chroma_list.empty() && !blue_chroma_list.empty()) {
    // 两类参考色度中心的距离。太小说明两类光色几乎一样，阈值方法本身不成立。
    suggestion.separation =
      color::mean_chromaticity(red_chroma_list).distance(color::mean_chromaticity(blue_chroma_list));
  } else {
    suggestion.separation = 0.0;
  }
  return suggestion;
}

ConfusionReport evaluate_thresholds(
  const ChromaticitySuggestion & thresholds, const std::vector<color::Rgb> & red_pixels,
  const std::vector<color::Rgb> & blue_pixels, const std::vector<color::Rgb> & background_pixels,
  int min_sum)
{
  ConfusionReport report;
  for (const color::Rgb & pixel : red_pixels) {
    if (classify_with(thresholds, pixel, min_sum) == 1) {
      ++report.red_hit;
    } else {
      ++report.red_miss;
    }
  }
  for (const color::Rgb & pixel : blue_pixels) {
    if (classify_with(thresholds, pixel, min_sum) == 2) {
      ++report.blue_hit;
    } else {
      ++report.blue_miss;
    }
  }
  for (const color::Rgb & pixel : background_pixels) {
    ++report.background_total;
    const int label = classify_with(thresholds, pixel, min_sum);
    if (label == 1 || label == 2) {
      ++report.background_false;
    }
  }
  return report;
}

FaceDominance face_dominance_samples(
  const std::vector<std::vector<color::Rgb>> & pixels_by_face)
{
  FaceDominance dominance;
  for (const std::vector<color::Rgb> & pixels : pixels_by_face) {
    int red = 0;
    int blue = 0;
    for (const color::Rgb & rgb : pixels) {
      const int total = rgb[0] + rgb[1] + rgb[2];
      if (total <= 0) {
        continue;
      }
      const double denominator = static_cast<double>(total);
      const double r = static_cast<double>(rgb[0]) / denominator;
      const double g = static_cast<double>(rgb[1]) / denominator;
      const double b = static_cast<double>(rgb[2]) / denominator;
      if (r >= 0.42 && r - g >= 0.10) {
        ++red;
      } else if (b >= 0.38 && b - r >= 0.10) {
        ++blue;
      }
    }
    const int colored = red + blue;
    if (colored == 0) {
      continue;
    }
    dominance.red_ratios.push_back(static_cast<double>(red) / static_cast<double>(colored));
    dominance.blue_ratios.push_back(static_cast<double>(blue) / static_cast<double>(colored));
  }
  if (!dominance.red_ratios.empty()) {
    double minimal = std::numeric_limits<double>::infinity();
    for (const double ratio : dominance.red_ratios) {
      minimal = std::min(minimal, std::abs(ratio - 0.5));
    }
    dominance.margin_red = minimal;
    dominance.mid = median_of(dominance.red_ratios);
  }
  return dominance;
}

Pose3 board_pose_from_rvec_tvec(const std::array<double, 3> & rvec, const Vec3 & tvec)
{
  const Vec3 axis{rvec[0], rvec[1], rvec[2]};
  const double angle = axis.norm();
  Matrix3 rotation{{
    {1.0, 0.0, 0.0},
    {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0},
  }};
  if (angle > 1e-12) {
    // Rodrigues：R = I cos + (1-cos) kk^T + sin [k]x
    const Vec3 unit = axis.scale(1.0 / angle);
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    const std::array<double, 3> k{{unit.x, unit.y, unit.z}};
    for (std::size_t row = 0; row < 3; ++row) {
      for (std::size_t column = 0; column < 3; ++column) {
        rotation[row][column] = (row == column ? cosine : 0.0) +
                                (1.0 - cosine) * k[row] * k[column];
      }
    }
    rotation[0][1] -= sine * unit.z;
    rotation[0][2] += sine * unit.y;
    rotation[1][0] += sine * unit.z;
    rotation[1][2] -= sine * unit.x;
    rotation[2][0] -= sine * unit.y;
    rotation[2][1] += sine * unit.x;
  }
  const std::array<double, 3> rpy = tf::rpy_from_matrix(rotation);
  return Pose3(tvec, rpy[0], rpy[1], rpy[2], "camera");
}

Dispersion summarize_dispersion(const std::vector<double> & values)
{
  Dispersion dispersion;
  if (values.empty()) {
    return dispersion;
  }
  const double sum = std::accumulate(values.begin(), values.end(), 0.0);
  dispersion.mean = sum / static_cast<double>(values.size());
  dispersion.min = *std::min_element(values.begin(), values.end());
  dispersion.max = *std::max_element(values.begin(), values.end());
  if (values.size() > 1) {
    double squared = 0.0;
    for (const double value : values) {
      squared += (value - dispersion.mean) * (value - dispersion.mean);
    }
    dispersion.std = std::sqrt(
      squared / static_cast<double>(values.size() - 1));  // ddof=1
  }
  return dispersion;
}

double diagonal_of_intrinsics(double fx, double fy)
{
  return std::sqrt(std::abs(fx * fy));
}
}  // namespace calibration
}  // namespace nvwa::facts

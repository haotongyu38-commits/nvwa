// 颜色模型：归一化色度判据 + 在线参考面自标定 + 面类型判定。
//
// 为什么不用 HSV 的 H
// -------------------
// 赛场顶灯的色温、机器人自身补光、以及 D435i 的自动曝光都会让 Hue 整体漂移，而**归一化
// 色度** r' = R/(R+G+B) 只依赖三通道比例，对整体亮度不敏感。实测同一块红色瓦楞纸在不同
// 曝光下 Hue 可漂 10 度以上，色度只漂 0.01 量级。
//
// 本模块的两个出口
// ----------------
// 1. classify(rgb) -> TeamColor：单像素三分类，供 2D 连通域使用。
// 2. classify_face(pixels) -> FaceColorStat：**面级**判据，供塔顶六面分类使用。
//    面级判据要回答的是"这个面是纯红 / 纯蓝 / 半红半蓝"，这是术语 12 的直接后果：
//    塔顶 4 个侧面半红半蓝、2 个顶面一红一蓝，所以**"像一个颜色"不等于"是纯色面"**。
//
// 三条门限的来历
// --------------
// * pure_dominance = 0.85：纯色面在正视下红蓝比接近 1.0，取 0.85 留出边缘/污渍余量；
//   同时**必须高于 0.65**，否则会把"半红半蓝但略偏"的面误判成纯色，把侧放件判成可用顶面
//   -> 8.1.4 送分给对手。
// * mixed_low/high = 0.35/0.65：半红半蓝面在透视与遮挡下比值会偏离 0.5，这个带宽覆盖了
//   实测偏差；落在带宽外又不达 pure_dominance 的区间输出 UNKNOWN（弃权）。
// * min_coverage = 0.60：面上有效彩色像素占比。低于它说明大量像素未分类（阴影、反光、
//   被遮挡），此时任何比值都不可信。
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "nvwa_facts/types.hpp"

namespace nvwa::facts
{
namespace color
{
using Rgb = std::array<int, 3>;

inline constexpr double REFERENCE_DISTANCE_MAX = 0.20;

inline constexpr double REFERENCE_SEPARATION_MIN = 0.05;

struct Chromaticity {
  double r = 0.0;
  double g = 0.0;
  double b = 0.0;

  static std::optional<Chromaticity> from_rgb(const Rgb & rgb);
  double distance(const Chromaticity & other) const;
};

struct FaceColorStat {
  UpFace up_face = UpFace::UNKNOWN;
  double red_ratio = 0.0;
  double blue_ratio = 0.0;
  double coverage = 0.0;
  int sample_pixels = 0;
  double confidence = 0.0;

  bool is_pure() const;
};

struct ColorModelOptions {
  // --- 单像素冷启动门限 ---
  int min_sum = 60;
  double red_r_min = 0.42;
  double red_r_minus_g_min = 0.10;
  double red_r_minus_b_min = 0.10;  // 红必须同时压过蓝（灰/暖灰 b≈r 时弃权）
  double blue_b_min = 0.38;
  double blue_b_minus_r_min = 0.10;
  double blue_b_minus_g_min = 0.10;  // 蓝必须同时压过绿（灰/冷灰 g≈b 时弃权）
  // --- 面级判据（术语 13 的直接后果）---
  double pure_dominance = 0.85;
  double mixed_low = 0.35;
  double mixed_high = 0.65;
  double min_coverage = 0.60;
  int min_samples = 20;
};

class ChromaticityColorModel
{
public:
  ChromaticityColorModel() = default;
  explicit ChromaticityColorModel(const ColorModelOptions & options);

  const ColorModelOptions & options() const;

  TeamColor classify(const Rgb & rgb) const;

  std::pair<TeamColor, double> color_ratio(const Rgb & rgb) const;

  std::vector<std::int8_t> classify_array(const std::vector<Rgb> & pixels) const;

  FaceColorStat classify_face(const std::vector<Rgb> & pixels) const;

  bool calibrate_from_faces(
    const std::vector<Rgb> & red_reference_pixels,
    const std::vector<Rgb> & blue_reference_pixels);

  bool has_reference() const;
  std::optional<Chromaticity> red_reference() const;
  std::optional<Chromaticity> blue_reference() const;

private:
  ColorModelOptions options_{};
  std::optional<Chromaticity> red_reference_;
  std::optional<Chromaticity> blue_reference_;
};

Chromaticity mean_chromaticity(const std::vector<Chromaticity> & samples);
}  // namespace color
}  // namespace nvwa::facts

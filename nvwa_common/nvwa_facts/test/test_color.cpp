// 颜色模型单测：纯色 / 半红半蓝 / 灰区弃权 / 暗像素 / 在线自标定。
//
// 这些断言防的是"送分"级别的错误：
// * 把半红半蓝的塔顶侧面判成纯色顶面 -> 8.1.4 把 40/80 分送给对方；
// * 把灰区（0.65-0.85）硬判成某一色 -> 同一种摆放方式在不同光照下给出相反结论；
// * 把地面绿/木色围栏判成红块 -> 行为树去抓空气，白白浪费一趟节拍；
// * 自标定被少量脏样本污染 -> 此后每一帧的分类都偏移，且日志里看不出从哪一帧开始错。
#include <gtest/gtest.h>

#include <vector>

#include "nvwa_facts/color.hpp"

namespace color = nvwa::facts::color;

using nvwa::facts::TeamColor;
using nvwa::facts::UpFace;

namespace
{
const color::Rgb kRed{223, 34, 34};
const color::Rgb kBlue{50, 0, 255};
const color::Rgb kGreen{30, 70, 30};    // 场地绿
const color::Rgb kWood{120, 90, 60};    // 偏暖的木色围栏（红分量很高）
const color::Rgb kNeutral{90, 80, 70}; // 中性灰褐（围栏背光面）
const color::Rgb kGrey{200, 200, 200};  // 白色/灰色墙面
const color::Rgb kDark{10, 10, 10};     // 阴影

std::vector<color::Rgb> repeat(const color::Rgb & rgb, int count)
{
  return std::vector<color::Rgb>(static_cast<std::size_t>(count), rgb);
}

std::vector<color::Rgb> mix_face(int red, int blue, int unknown = 0)
{
  std::vector<color::Rgb> pixels;
  pixels.insert(pixels.end(), static_cast<std::size_t>(red), kRed);
  pixels.insert(pixels.end(), static_cast<std::size_t>(blue), kBlue);
  pixels.insert(pixels.end(), static_cast<std::size_t>(unknown), kDark);
  return pixels;
}
}  // namespace

TEST(ColorTest, SinglePixelClassifiesPureColors)
{
  const color::ChromaticityColorModel model;
  EXPECT_EQ(model.classify(kRed), TeamColor::RED);
  EXPECT_EQ(model.classify(kBlue), TeamColor::BLUE);
  // 背景必须落进 UNKNOWN：判成红蓝就等于让行为树去抓空气。
  EXPECT_EQ(model.classify(kGreen), TeamColor::UNKNOWN);
  EXPECT_EQ(model.classify(kNeutral), TeamColor::UNKNOWN);
  EXPECT_EQ(model.classify(kGrey), TeamColor::UNKNOWN);
  // 太暗的像素（三通道和 < 60）：任何比值都是噪声。
  EXPECT_EQ(model.classify(kDark), TeamColor::UNKNOWN);
  EXPECT_EQ(model.classify(color::Rgb{0, 0, 0}), TeamColor::UNKNOWN);
}

TEST(ColorTest, CoolAndWarmGreyAreNotColored)
{
  // 实拍杂背景的假框主因：低饱和冷灰/暖灰（g≈b 或 r≈b）被误判成蓝/红。
  // 目标色必须同时压过**两个**通道才算命中。
  const color::ChromaticityColorModel model;
  // 冷灰（g 接近 b，老模型只查 b-r 会判蓝）：b-r=0.116>=0.10 但 b-g=0.038<0.10 -> 弃权。
  EXPECT_EQ(model.classify(color::Rgb{70, 90, 100}), TeamColor::UNKNOWN);
  // 暖灰（r 接近 b）：r=0.429>=0.42 且 r-g=0.19>=0.10，**老规则会判红**；
  // 新规则 r-b=0.095<0.10 -> 弃权。这才能证明新增的 r-b 压制生效。
  EXPECT_EQ(model.classify(color::Rgb{135, 75, 105}), TeamColor::UNKNOWN);
  // 纯蓝/纯红仍命中。
  EXPECT_EQ(model.classify(kBlue), TeamColor::BLUE);
  EXPECT_EQ(model.classify(kRed), TeamColor::RED);
}

TEST(ColorTest, ColorRatioGivesPurityForWeighting)
{
  const color::ChromaticityColorModel model;
  const std::pair<TeamColor, double> red = model.color_ratio(kRed);
  EXPECT_EQ(red.first, TeamColor::RED);
  // 纯度 = r' - b'，天然落在 [0,1]，用于给面级统计加权（边缘混色像素权重应更低）。
  EXPECT_GT(red.second, 0.5);
  EXPECT_LE(red.second, 1.0);

  const std::pair<TeamColor, double> blue = model.color_ratio(kBlue);
  EXPECT_EQ(blue.first, TeamColor::BLUE);
  EXPECT_GT(blue.second, 0.5);

  const std::pair<TeamColor, double> unknown = model.color_ratio(kGreen);
  EXPECT_EQ(unknown.first, TeamColor::UNKNOWN);
  EXPECT_DOUBLE_EQ(unknown.second, 0.0);
}

TEST(ColorTest, ClassifyArrayMatchesPerPixelClassification)
{
  // Python 版有"逐个 classify"与"numpy 向量化"两套实现，靠对拍保证等价；
  // C++ 侧只有一个实现，这里仍然固定住"批量接口的语义 = 逐像素语义"。
  const color::ChromaticityColorModel model;
  const std::vector<color::Rgb> pixels{kRed, kBlue, kGreen, kDark, kGrey};
  const std::vector<std::int8_t> labels = model.classify_array(pixels);
  ASSERT_EQ(labels.size(), pixels.size());
  EXPECT_EQ(labels[0], 1);  // RED
  EXPECT_EQ(labels[1], 2);  // BLUE
  EXPECT_EQ(labels[2], 0);  // UNKNOWN
  EXPECT_EQ(labels[3], 0);
  EXPECT_EQ(labels[4], 0);
}

TEST(ColorTest, PureFaceIsRecognised)
{
  const color::ChromaticityColorModel model;
  const color::FaceColorStat red = model.classify_face(repeat(kRed, 120));
  EXPECT_EQ(red.up_face, UpFace::PURE_RED);
  EXPECT_TRUE(red.is_pure());
  EXPECT_DOUBLE_EQ(red.red_ratio, 1.0);
  EXPECT_DOUBLE_EQ(red.coverage, 1.0);
  EXPECT_EQ(red.sample_pixels, 120);
  EXPECT_GT(red.confidence, 0.8);

  const color::FaceColorStat blue = model.classify_face(repeat(kBlue, 120));
  EXPECT_EQ(blue.up_face, UpFace::PURE_BLUE);
  EXPECT_TRUE(blue.is_pure());
  EXPECT_DOUBLE_EQ(blue.blue_ratio, 1.0);
}

TEST(ColorTest, ColdStartThresholdsCannotSeparateWarmBrown)
{
  // 冷启动固定门限（r' >= 0.42 且 r'-g' >= 0.10）**认不出**偏暖的木色围栏：
  // (120,90,60) 的 r'=0.444、r'-g'=0.111，两条都刚好过线。这不是判据写错，而是
  // 归一化色度在"红->棕"这条连续谱上本来就没有明确边界，所以**必须做在线自标定**。
  // 这条断言把"为什么需要自标定"钉在测试里：谁把自标定删掉，这里会先提醒他代价是什么。
  const color::ChromaticityColorModel cold_start;
  EXPECT_EQ(cold_start.classify(kWood), TeamColor::RED);

  // 用场上恒定存在的红/蓝参考面标定之后，同一个像素就落到参考距离之外 -> UNKNOWN。
  color::ChromaticityColorModel calibrated;
  ASSERT_TRUE(calibrated.calibrate_from_faces(repeat(kRed, 40), repeat(kBlue, 40)));
  EXPECT_EQ(calibrated.classify(kWood), TeamColor::UNKNOWN);
  EXPECT_EQ(calibrated.classify(kRed), TeamColor::RED);
}

TEST(ColorTest, HalfRedHalfBlueFaceIsMixedNotPure)
{
  // 术语 13：塔顶 4 个侧面半红半蓝。红占比 0.5 必须判 MIXED，
  // 且 0.5 远低于 pure_dominance(0.85) —— 这就是"开赛初态不能直接封顶"的代码表达（4.1.4）。
  const color::ChromaticityColorModel model;
  const color::FaceColorStat mixed = model.classify_face(mix_face(60, 60));
  EXPECT_EQ(mixed.up_face, UpFace::MIXED);
  EXPECT_FALSE(mixed.is_pure());
  EXPECT_NEAR(mixed.red_ratio, 0.5, 1e-12);
  EXPECT_NEAR(mixed.blue_ratio, 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(mixed.coverage, 1.0);
  // 对半分时 margin=0 -> separation=0 -> confidence = coverage*0.6
  EXPECT_NEAR(mixed.confidence, 0.6, 1e-12);
}

TEST(ColorTest, GreyZoneFaceAbstains)
{
  // 红占比 0.75 落在 (mixed_high=0.65, pure_dominance=0.85) 之间：
  // 既不像纯色、也不像对半分。**必须弃权**（UNKNOWN）并压低置信度。
  // 若这里硬判 PURE_RED，一个略偏的侧放件就会被当成可用顶面（3.5.6 送分）。
  const color::ChromaticityColorModel model;
  const color::FaceColorStat ambiguous = model.classify_face(mix_face(75, 25));
  EXPECT_EQ(ambiguous.up_face, UpFace::UNKNOWN);
  EXPECT_NEAR(ambiguous.red_ratio, 0.75, 1e-12);
  EXPECT_DOUBLE_EQ(ambiguous.coverage, 1.0);
  // 弃权结论必须自带低置信度（乘 0.3），否则消费方会拿 UNKNOWN 当"有把握地不知道"。
  EXPECT_LT(ambiguous.confidence, 0.7);
}

TEST(ColorTest, LowCoverageFaceAbstains)
{
  // 一半像素未分类（半边阴影/被夹爪挡住）：任何比值都不可信，即使全是红色。
  const color::ChromaticityColorModel model;
  const color::FaceColorStat stat = model.classify_face(mix_face(60, 0, 60));
  EXPECT_EQ(stat.up_face, UpFace::UNKNOWN);
  EXPECT_NEAR(stat.coverage, 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(stat.red_ratio, 1.0);
  EXPECT_NEAR(stat.confidence, 0.25, 1e-12);  // coverage * 0.5
}

TEST(ColorTest, TooFewSamplesAbstain)
{
  const color::ChromaticityColorModel model;
  const color::FaceColorStat stat = model.classify_face(repeat(kRed, 19));  // min_samples=20
  EXPECT_EQ(stat.up_face, UpFace::UNKNOWN);
  EXPECT_EQ(stat.sample_pixels, 19);
  EXPECT_DOUBLE_EQ(stat.confidence, 0.0);
  // 完全没有彩色像素时同样弃权。
  const color::FaceColorStat grey = model.classify_face(repeat(kGrey, 60));
  EXPECT_EQ(grey.up_face, UpFace::UNKNOWN);
  EXPECT_DOUBLE_EQ(grey.red_ratio, 0.0);
}

TEST(ColorTest, OnlineCalibrationMovesToNearestReference)
{
  color::ChromaticityColorModel model;
  EXPECT_FALSE(model.has_reference());
  EXPECT_TRUE(model.calibrate_from_faces(repeat(kRed, 40), repeat(kBlue, 40)));
  EXPECT_TRUE(model.has_reference());
  ASSERT_TRUE(model.red_reference().has_value());
  // 参考色度必须在红色一侧（r' 最大）。
  EXPECT_GT(model.red_reference()->r, 0.6);
  EXPECT_GT(model.blue_reference()->b, 0.8);
  // 标定之后仍然分得清红蓝，且背景依旧 UNKNOWN（参考距离 0.20 之外）。
  EXPECT_EQ(model.classify(kRed), TeamColor::RED);
  EXPECT_EQ(model.classify(kBlue), TeamColor::BLUE);
  EXPECT_EQ(model.classify(kGreen), TeamColor::UNKNOWN);
}

TEST(ColorTest, CalibrationWithTooFewSamplesKeepsOldReference)
{
  // 宁可继续用旧参考，也不要用少量脏样本污染判据 —— 否则此后每一帧都偏移，
  // 而且没有任何日志能指出"是从哪一帧开始错的"。
  color::ChromaticityColorModel model;
  ASSERT_TRUE(model.calibrate_from_faces(repeat(kRed, 40), repeat(kBlue, 40)));
  const color::Chromaticity red_before = *model.red_reference();

  EXPECT_FALSE(model.calibrate_from_faces(repeat(kGrey, 5), repeat(kGrey, 5)));
  EXPECT_TRUE(model.has_reference());
  EXPECT_DOUBLE_EQ(model.red_reference()->r, red_before.r);
  EXPECT_DOUBLE_EQ(model.red_reference()->g, red_before.g);
  EXPECT_EQ(model.classify(kRed), TeamColor::RED);
}

TEST(ColorTest, CalibrationWithInseparableColorsClearsReference)
{
  // 两类样本几乎同色（光照太差或采样被污染）时，任何阈值都无法把红蓝分开。
  // 必须**清空参考并报失败**，而不是给出一组"看起来标定成功"的数。
  color::ChromaticityColorModel model;
  ASSERT_TRUE(model.calibrate_from_faces(repeat(kRed, 40), repeat(kBlue, 40)));
  const std::vector<color::Rgb> almost_red = repeat(color::Rgb{180, 60, 60}, 40);
  const std::vector<color::Rgb> almost_same = repeat(color::Rgb{182, 62, 62}, 40);
  EXPECT_FALSE(model.calibrate_from_faces(almost_red, almost_same));
  EXPECT_FALSE(model.has_reference());
  // 参考被清空后退回冷启动门限，仍然要能认出纯红。
  EXPECT_EQ(model.classify(kRed), TeamColor::RED);
}

TEST(ColorTest, OptionsAreReportedForDiagnostics)
{
  // 现场要能打印"这套判据到底用的是哪组数"，否则调参只能靠猜。
  color::ColorModelOptions options;
  options.pure_dominance = 0.90;
  options.min_samples = 30;
  const color::ChromaticityColorModel model(options);
  EXPECT_DOUBLE_EQ(model.options().pure_dominance, 0.90);
  EXPECT_EQ(model.options().min_samples, 30);
  // min_samples 生效：29 个样本仍然弃权。
  EXPECT_EQ(model.classify_face(repeat(kRed, 29)).up_face, UpFace::UNKNOWN);
  EXPECT_EQ(model.classify_face(repeat(kRed, 30)).up_face, UpFace::PURE_RED);
}

TEST(ColorTest, ChromaticityArithmetic)
{
  const std::optional<color::Chromaticity> red = color::Chromaticity::from_rgb(kRed);
  ASSERT_TRUE(red.has_value());
  EXPECT_NEAR(red->r + red->g + red->b, 1.0, 1e-12);
  // 全黑像素没有色度：返回 nullopt 而不是 (0,0,0)，否则会拉低参考色度。
  EXPECT_FALSE(color::Chromaticity::from_rgb(color::Rgb{0, 0, 0}).has_value());
  // 同色距离 0，红蓝距离 > 0.3（可分离）。
  EXPECT_DOUBLE_EQ(red->distance(*red), 0.0);
  const std::optional<color::Chromaticity> blue = color::Chromaticity::from_rgb(kBlue);
  ASSERT_TRUE(blue.has_value());
  EXPECT_GT(red->distance(*blue), 0.3);
  // 均值：色度向量和为 1，逐分量平均后仍和为 1。
  const color::Chromaticity mean = color::mean_chromaticity({*red, *red, *red, *red});
  EXPECT_NEAR(mean.r, red->r, 1e-12);
  EXPECT_NEAR(mean.g + mean.r + mean.b, 1.0, 1e-12);
}

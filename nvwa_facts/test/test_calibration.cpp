// 标定纯函数测试（**不需要 ROS、不需要相机**）。
//
// 为什么标定也要单测：标定结果会作为常量写进配置并影响之后**每一帧**的判据：
// * 外参高度写错 30 mm -> O_box / O_top 的俯角 gamma 全错，可观测性判定反过来；
// * 色度阈值调松一点 -> 地面反光被当成红块，行为树去抓空气；
// * 内参套错分辨率 -> 2D 框与 3D 点整体错位，运行时一句报错都没有。
//
// 这些错误在赛场上表现为"偶尔抓空""颜色偶尔判错"，极难定位。所以标定的算法部分必须有
// 单测：至少保证**往返自洽**（构造真值 -> 解一遍 -> 必须还原），以及"自检指标真的会跳"。
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "nvwa_facts/calibration.hpp"
#include "nvwa_facts/tf.hpp"

namespace calibration = nvwa::facts::calibration;
namespace tf = nvwa::facts::tf;
namespace color = nvwa::facts::color;

using nvwa::facts::Pose3;
using nvwa::facts::Vec3;

namespace
{
constexpr double kPi = 3.14159265358979323846;

const color::Rgb kRed{223, 34, 34};
const color::Rgb kBlue{50, 0, 255};
const color::Rgb kBackgroundGreen{30, 70, 30};
const color::Rgb kBackgroundWood{120, 90, 60};
const color::Rgb kBackgroundGrey{200, 200, 200};

std::vector<color::Rgb> repeat(const color::Rgb & rgb, int count)
{
  return std::vector<color::Rgb>(static_cast<std::size_t>(count), rgb);
}

tf::Transform to_transform(const Pose3 & pose)
{
  return tf::Transform::from_rpy(pose.position, pose.roll, pose.pitch, pose.yaw);
}

Pose3 board_in_camera(const Pose3 & truth, const Pose3 & board)
{
  const tf::Transform camera_to_board = to_transform(truth).inverse().compose(to_transform(board));
  const std::array<double, 3> rpy = tf::rpy_from_matrix(camera_to_board.rotation);
  return Pose3(camera_to_board.translation, rpy[0], rpy[1], rpy[2], "camera");
}
}  // namespace

// ---------------------------------------------------------------------------
// 内参
// ---------------------------------------------------------------------------
TEST(CalibrationIntrinsicsTest, TypicalDepthIntrinsicsPass)
{
  // 848x480 / f~447 是 D435i 深度图的典型值，必须判合理。
  const std::pair<bool, std::string> sane = calibration::check_intrinsics_sane(447.0, 447.0, 848, 480);
  EXPECT_TRUE(sane.first) << sane.second;
  EXPECT_NE(sane.second.find("0.53"), std::string::npos) << sane.second;  // f/W
}

TEST(CalibrationIntrinsicsTest, WrongResolutionIsRejected)
{
  // f~447 却声称 1920 宽 —— 这就是"内参套错分辨率"的典型症状。
  // 实际影响：2D 框与 3D 点错位 2.26 倍，而运行时没有任何报错。
  const std::pair<bool, std::string> sane =
    calibration::check_intrinsics_sane(447.0, 447.0, 1920, 1080);
  EXPECT_FALSE(sane.first);
  EXPECT_NE(sane.second.find("不匹配"), std::string::npos) << sane.second;
}

TEST(CalibrationIntrinsicsTest, NonSquarePixelsAndNegativeFocalAreRejected)
{
  // 方形像素相机 fx ~= fy；相差 10% 以上通常是把行/列填反了。
  EXPECT_FALSE(calibration::check_intrinsics_sane(447.0, 300.0, 848, 480).first);
  EXPECT_FALSE(calibration::check_intrinsics_sane(0.0, 447.0, 848, 480).first);
  EXPECT_FALSE(calibration::check_intrinsics_sane(-447.0, -447.0, 848, 480).first);
}

TEST(CalibrationIntrinsicsTest, ResultRequiresEnoughViewsAndLowRms)
{
  calibration::IntrinsicsResult good;
  good.fx = good.fy = 447.0;
  good.cx = 424.0;
  good.cy = 240.0;
  good.width = 848;
  good.height = 480;
  good.dist = {0.0, 0.0, 0.0, 0.0, 0.0};
  good.rms_px = 0.31;
  good.n_views = 12;
  EXPECT_TRUE(good.ok());

  good.rms_px = 0.90;  // 超 0.5 px：多半是标定板不平/图像糊/内角点数填错
  EXPECT_FALSE(good.ok());

  good.rms_px = 0.20;
  good.n_views = 5;  // 帧数不足：视角覆盖不够，外参会在另一个方向上错
  EXPECT_FALSE(good.ok());
}

TEST(CalibrationIntrinsicsTest, YamlFragmentIsPasteable)
{
  calibration::IntrinsicsResult result;
  result.fx = 447.0;
  result.fy = 447.0;
  result.cx = 424.0;
  result.cy = 240.0;
  result.width = 848;
  result.height = 480;
  result.dist = {0.1, -0.2};
  result.rms_px = 0.3;
  result.n_views = 12;
  const std::string fragment = result.to_yaml_fragment();
  for (const char * key :
    {"intrinsics:", "fx: 447.00", "fy: 447.00", "cx: 424.00", "cy: 240.00", "width: 848",
      "height: 480"})
  {
    EXPECT_NE(fragment.find(key), std::string::npos) << key << " 不在片段里";
  }
  // 畸变参数不写进配置：本栈假定驱动已去畸变，写进去会让人以为节点自己会做校正。
  EXPECT_EQ(fragment.find("dist"), std::string::npos) << fragment;
}

TEST(CalibrationIntrinsicsTest, CompareWithReportedFlagsMismatch)
{
  calibration::IntrinsicsResult result;
  result.fx = 447.0;
  result.fy = 447.0;
  result.cx = 424.0;
  result.cy = 240.0;
  EXPECT_NE(result.compare_with_reported(445.0, 424.0, 241.0).find("一致"), std::string::npos);
  EXPECT_NE(result.compare_with_reported(615.0, 424.0, 240.0).find("不一致"), std::string::npos);
  // 驱动没给内参时不能假装检查过。
  EXPECT_NE(result.compare_with_reported(0.0, 0.0, 0.0).find("无法交叉检查"), std::string::npos);
}

// ---------------------------------------------------------------------------
// 外参
// ---------------------------------------------------------------------------
TEST(CalibrationExtrinsicsTest, RoundTripRecoversTranslationAndRotation)
{
  // 真值取 vision.yaml 里的典型装法：0.22/0/1.28，roll=-90 度，yaw=-90 度。
  const Pose3 truth(
    Vec3(0.22, 0.0, 1.28), -kPi / 2.0, 0.0, -kPi / 2.0, "base_link");
  const Pose3 observed = board_in_camera(truth, Pose3());
  // 反推出来的"板在相机系"必须是板朝上、板心在相机前方某处（否则构造本身就错了）。
  EXPECT_GT(observed.position.norm(), 0.5);

  const std::vector<Pose3> samples(8, observed);
  const calibration::ExtrinsicsResult result = calibration::solve_camera_to_base(samples);
  EXPECT_NEAR(result.translation.x, 0.22, 1e-6);
  EXPECT_NEAR(result.translation.y, 0.0, 1e-6);
  EXPECT_NEAR(result.translation.z, 1.28, 1e-6);
  EXPECT_NEAR(result.roll, -kPi / 2.0, 1e-6);
  EXPECT_NEAR(result.pitch, 0.0, 1e-6);
  EXPECT_NEAR(result.yaw, -kPi / 2.0, 1e-6);
  EXPECT_EQ(result.n_samples, 8);
  EXPECT_LT(result.rms_m, 1e-9);
  EXPECT_LT(result.rotation_spread_deg, 1e-6);
  EXPECT_TRUE(result.ok()) << "完全一致的数据必须判合格";
}

TEST(CalibrationExtrinsicsTest, RotationSpreadDetectsInconsistentFrame)
{
  // 一帧被污染（板被碰了 / 内参错 / 某帧 PnP 解岔）：这正是这套标定**唯一能自证**的部分。
  // 它不能证明板摆得正，但能证明"多帧解出来的是同一个东西"。
  const Pose3 truth(Vec3(0.22, 0.0, 1.28), -kPi / 2.0, 0.0, -kPi / 2.0, "base_link");
  const Pose3 observed = board_in_camera(truth, Pose3());
  const Pose3 drifted(
    observed.position, observed.roll + 0.05, observed.pitch, observed.yaw, "camera");  // ~2.9 度

  std::vector<Pose3> samples(6, observed);
  samples.push_back(drifted);
  const calibration::ExtrinsicsResult result = calibration::solve_camera_to_base(samples);
  EXPECT_GT(result.rotation_spread_deg, 0.5);
  EXPECT_FALSE(result.ok()) << "旋转离散超 1 度时必须判失败，否则偏差会被写进配置";

  // 全部一致时离散度必须真正接近 0（否则这个自检指标本身没有分辨力）。
  const calibration::ExtrinsicsResult clean =
    calibration::solve_camera_to_base(std::vector<Pose3>(6, observed));
  EXPECT_LT(clean.rotation_spread_deg, 1e-6);
}

TEST(CalibrationExtrinsicsTest, EmptyInputIsFlaggedNotCrashed)
{
  const calibration::ExtrinsicsResult result = calibration::solve_camera_to_base({});
  EXPECT_EQ(result.n_samples, 0);
  EXPECT_FALSE(result.ok());
  EXPECT_FALSE(std::isfinite(result.rms_m));
  EXPECT_FALSE(std::isfinite(result.rotation_spread_deg));
}

TEST(CalibrationExtrinsicsTest, BoardPoseInBaseIsHonoured)
{
  // 板心不一定正好在底盘原点：给它一个已知偏移后，解算结果必须相应平移回来，
  // 否则"标定脚本忘了把板摆到原点"会变成外参里一个恒定的 100 mm 偏差。
  const Pose3 truth(Vec3(0.22, 0.0, 1.28), -kPi / 2.0, 0.0, -kPi / 2.0, "base_link");
  const Pose3 board_offset(Vec3(0.30, 0.10, 0.0));
  const std::vector<Pose3> samples(6, board_in_camera(truth, board_offset));
  const calibration::ExtrinsicsResult result =
    calibration::solve_camera_to_base(samples, board_offset);
  EXPECT_NEAR(result.translation.x, 0.22, 1e-6);
  EXPECT_NEAR(result.translation.y, 0.0, 1e-6);
  EXPECT_NEAR(result.translation.z, 1.28, 1e-6);
}

TEST(CalibrationExtrinsicsTest, HeightCheckAndYamlFragment)
{
  const Pose3 truth(Vec3(0.22, 0.0, 1.28), -kPi / 2.0, 0.0, -kPi / 2.0, "base_link");
  const calibration::ExtrinsicsResult result =
    calibration::solve_camera_to_base(std::vector<Pose3>(6, board_in_camera(truth, Pose3())));
  EXPECT_NE(result.height_check(1.28).find("一致"), std::string::npos);
  EXPECT_NE(result.height_check(1.00).find("偏差"), std::string::npos);
  EXPECT_NE(result.height_check().find("1.280"), std::string::npos);

  const std::string fragment = result.to_yaml_fragment();
  EXPECT_NE(fragment.find("head_camera_to_base"), std::string::npos);
  EXPECT_NE(fragment.find("translation: ["), std::string::npos);
  EXPECT_NE(fragment.find("rpy: ["), std::string::npos);

  const Pose3 pose = result.as_pose();
  EXPECT_EQ(pose.frame_id, "base_link");
  EXPECT_NEAR(pose.position.z, 1.28, 1e-6);
}

TEST(CalibrationExtrinsicsTest, RotationHelpers)
{
  const nvwa::facts::Matrix3 identity = tf::Transform::identity().rotation;
  const nvwa::facts::Matrix3 yawed =
    tf::Transform::from_rpy(Vec3(0.0, 0.0, 0.0), 0.0, 0.0, 0.1).rotation;
  // 0.1 rad = 5.7296 度
  EXPECT_NEAR(calibration::rotation_angle_between(identity, yawed), 0.1 * 180.0 / kPi, 1e-9);
  EXPECT_NEAR(calibration::rotation_angle_between(identity, identity), 0.0, 1e-9);

  // R^T * v：绕 Z 转 90 度后 x 轴指向 y，因此把 (1,0,0) 换回源系是 (0,-1,0)。
  const nvwa::facts::Matrix3 quarter =
    tf::Transform::from_rpy(Vec3(0.0, 0.0, 0.0), 0.0, 0.0, kPi / 2.0).rotation;
  const Vec3 back = calibration::rotation_inverse_apply(quarter, Vec3(1.0, 0.0, 0.0));
  EXPECT_NEAR(back.x, 0.0, 1e-9);
  EXPECT_NEAR(back.y, -1.0, 1e-9);
}

TEST(CalibrationExtrinsicsTest, BoardPoseFromRvecTvec)
{
  // Rodrigues 由本包自己实现（不链接 OpenCV），但语义必须与 cv2.Rodrigues 一致。
  const Pose3 identity = calibration::board_pose_from_rvec_tvec(
    {{0.0, 0.0, 0.0}}, Vec3(0.1, 0.2, 0.5));
  EXPECT_NEAR(identity.position.z, 0.5, 1e-12);
  EXPECT_NEAR(identity.roll, 0.0, 1e-12);
  EXPECT_NEAR(identity.pitch, 0.0, 1e-12);
  EXPECT_NEAR(identity.yaw, 0.0, 1e-12);
  EXPECT_EQ(identity.frame_id, "camera");

  const Pose3 turned = calibration::board_pose_from_rvec_tvec(
    {{0.0, 0.0, kPi / 2.0}}, Vec3(0.0, 0.0, 1.0));
  EXPECT_NEAR(turned.yaw, kPi / 2.0, 1e-12);
  // 旋转向量长度就是角度：同一个轴、2 倍角度 -> 2 倍旋转。
  const Pose3 doubled = calibration::board_pose_from_rvec_tvec(
    {{0.0, 0.0, kPi / 4.0}}, Vec3(0.0, 0.0, 1.0));
  EXPECT_NEAR(doubled.yaw, kPi / 4.0, 1e-12);
}

// ---------------------------------------------------------------------------
// 色度阈值
// ---------------------------------------------------------------------------
TEST(CalibrationChromaticityTest, SuggestionSeparatesRedAndBlue)
{
  const std::vector<color::Rgb> red = repeat(kRed, 200);
  const std::vector<color::Rgb> blue = repeat(kBlue, 200);
  const calibration::ChromaticitySuggestion suggestion =
    calibration::suggest_chromaticity(red, blue);
  EXPECT_TRUE(suggestion.ok());
  EXPECT_EQ(suggestion.red_samples, 200);
  EXPECT_EQ(suggestion.blue_samples, 200);
  EXPECT_GT(suggestion.separation, 0.3) << "红蓝参考色应该离得很远";
  // 分位数减余量：阈值必须严格低于实测色度（否则同一块件会被自己判成 UNKNOWN）。
  EXPECT_LT(suggestion.red_r_min, 0.77);
  EXPECT_GT(suggestion.red_r_min, 0.60);

  const calibration::ConfusionReport report =
    calibration::evaluate_thresholds(suggestion, red, blue);
  EXPECT_NEAR(report.red_recall(), 1.0, 1e-12);
  EXPECT_NEAR(report.blue_recall(), 1.0, 1e-12);
}

TEST(CalibrationChromaticityTest, BackgroundIsNotMisclassified)
{
  // 场地绿、木色、灰色都必须落进 UNKNOWN。这是最容易漏掉、也最致命的指标：
  // 地面一点反光被当成红块，行为树就会去抓空气。
  const std::vector<color::Rgb> red = repeat(kRed, 200);
  const std::vector<color::Rgb> blue = repeat(kBlue, 200);
  const std::vector<color::Rgb> background = [] {
      std::vector<color::Rgb> pixels = repeat(kBackgroundGreen, 100);
      const std::vector<color::Rgb> wood = repeat(kBackgroundWood, 100);
      const std::vector<color::Rgb> grey = repeat(kBackgroundGrey, 100);
      pixels.insert(pixels.end(), wood.begin(), wood.end());
      pixels.insert(pixels.end(), grey.begin(), grey.end());
      return pixels;
    }();

  const calibration::ChromaticitySuggestion suggestion =
    calibration::suggest_chromaticity(red, blue);
  const calibration::ConfusionReport report =
    calibration::evaluate_thresholds(suggestion, red, blue, background);
  EXPECT_EQ(report.background_total, 300);
  EXPECT_EQ(report.background_false, 0) << "背景误判会把行为树引向空气";
  EXPECT_NEAR(report.background_false_rate(), 0.0, 1e-12);
  EXPECT_NE(report.report().find("背景误判"), std::string::npos);
}

TEST(CalibrationChromaticityTest, TooFewSamplesIsFlagged)
{
  const calibration::ChromaticitySuggestion suggestion =
    calibration::suggest_chromaticity(repeat(kRed, 10), repeat(kBlue, 10));
  EXPECT_FALSE(suggestion.ok()) << "样本 <50 不应判合格";
  EXPECT_EQ(suggestion.red_samples, 10);
}

TEST(CalibrationChromaticityTest, IdenticalClassesHaveNoSeparation)
{
  // 两类样本光色几乎一样（光照太差 / 采样被污染）时必须暴露出来：
  // 此时**任何**阈值都无法把红蓝分开，脚本应拒绝给出建议。
  const calibration::ChromaticitySuggestion suggestion = calibration::suggest_chromaticity(
    repeat(color::Rgb{180, 60, 60}, 100), repeat(color::Rgb{182, 62, 62}, 100));
  EXPECT_LT(suggestion.separation, 0.05);
  EXPECT_FALSE(suggestion.ok());
}

TEST(CalibrationChromaticityTest, YamlFragmentMatchesConfigShape)
{
  calibration::ChromaticitySuggestion suggestion;
  suggestion.red_r_min = 0.42;
  suggestion.red_r_minus_g_min = 0.10;
  suggestion.blue_b_min = 0.38;
  suggestion.blue_b_minus_r_min = 0.10;
  suggestion.red_samples = 200;
  suggestion.blue_samples = 200;
  suggestion.separation = 0.4;
  const std::string fragment = suggestion.to_yaml_fragment();
  EXPECT_NE(fragment.find("chromaticity:"), std::string::npos);
  EXPECT_NE(fragment.find("r_min: 0.420"), std::string::npos);
  EXPECT_NE(fragment.find("b_min: 0.380"), std::string::npos);
  EXPECT_NE(fragment.find("r_minus_g_min"), std::string::npos);
}

TEST(CalibrationChromaticityTest, MixedFaceSitsNearHalf)
{
  // 半红半蓝面（术语 12 的塔顶侧面）红占比必须 ~0.5，且"离 0.5 的余量" ~0。
  // 这条断言是 pure_dominance=0.85 的依据：0.5 远低于 0.85，所以侧放件不会被判成纯色顶面。
  const std::vector<std::vector<color::Rgb>> faces{
    repeat(kRed, 120), [&] {
      std::vector<color::Rgb> mixed = repeat(kRed, 60);
      const std::vector<color::Rgb> blue = repeat(kBlue, 60);
      mixed.insert(mixed.end(), blue.begin(), blue.end());
      return mixed;
    }()};
  const calibration::FaceDominance dominance = calibration::face_dominance_samples(faces);
  ASSERT_EQ(dominance.red_ratios.size(), 2U);
  std::vector<double> sorted = dominance.red_ratios;
  std::sort(sorted.begin(), sorted.end());
  EXPECT_NEAR(sorted[0], 0.5, 1e-3);
  EXPECT_NEAR(sorted[1], 1.0, 1e-3);
  EXPECT_NEAR(dominance.margin_red, 0.0, 1e-3);
  EXPECT_NEAR(dominance.mid, 0.75, 1e-3);  // 中位数
  EXPECT_LT(sorted[0], 0.85) << "半红半蓝面必须落在 pure_dominance 之下";
  EXPECT_GE(sorted[1], 0.85) << "纯色面必须能达到 pure_dominance";
  // 没有彩色像素的面不参与统计（否则会被记成 0 占比，把余量算错）。
  const calibration::FaceDominance empty =
    calibration::face_dominance_samples({repeat(kBackgroundGreen, 30)});
  EXPECT_TRUE(empty.red_ratios.empty());
}

// ---------------------------------------------------------------------------
// 杂项工具
// ---------------------------------------------------------------------------
TEST(CalibrationUtilityTest, SummarizeDispersionUsesSampleStd)
{
  const calibration::Dispersion dispersion = calibration::summarize_dispersion({1.0, 2.0, 3.0, 4.0});
  EXPECT_NEAR(dispersion.mean, 2.5, 1e-12);
  EXPECT_NEAR(dispersion.std, std::sqrt(5.0 / 3.0), 1e-12);  // ddof=1
  EXPECT_NEAR(dispersion.min, 1.0, 1e-12);
  EXPECT_NEAR(dispersion.max, 4.0, 1e-12);
  // 单样本时样本标准差无定义，按 0 处理（不能给 inf，否则打印出来的重复性吓人）。
  EXPECT_DOUBLE_EQ(calibration::summarize_dispersion({7.0}).std, 0.0);
  EXPECT_DOUBLE_EQ(calibration::summarize_dispersion({}).mean, 0.0);
}

TEST(CalibrationUtilityTest, DiagonalOfIntrinsicsIsGeometricMean)
{
  EXPECT_NEAR(calibration::diagonal_of_intrinsics(447.0, 447.0), 447.0, 1e-9);
  EXPECT_NEAR(calibration::diagonal_of_intrinsics(400.0, 900.0), 600.0, 1e-9);
  // fx/fy 异号（填错行）时也不能返回 NaN：用绝对值兜住。
  EXPECT_NEAR(calibration::diagonal_of_intrinsics(-400.0, 900.0), 600.0, 1e-9);
}

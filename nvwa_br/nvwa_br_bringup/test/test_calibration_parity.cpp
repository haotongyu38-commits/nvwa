// 与原 Python 单测对齐的关键断言：内参合理性检查、外参解算往返、
// 以及"vision.yaml 随包安装"这条参数中心的前提。
//
// 为什么留着这几条：它们是标定工具**唯一能自证的东西**。外参解算的往返自洽性
// （构造真值 -> 反推观测 -> 解算器必须还原）一旦失守，工具会给出"看起来合理"
// 的错误外参，而现场没有任何其它手段能发现 —— 表现为抓取点整体偏移一个相机高度。
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include "nvwa_br_bringup/calib_extrinsics.hpp"
#include "nvwa_br_bringup/calib_intrinsics.hpp"
#include "nvwa_br_bringup/fake_odom.hpp"
#include "nvwa_facts/calibration.hpp"
#include "nvwa_facts/config.hpp"
#include "nvwa_facts/tf.hpp"
#include "nvwa_facts/types.hpp"

namespace
{
using namespace nvwa::facts;  // NOLINT(readability/namespace)
}  // namespace

TEST(IntrinsicsSane, CatchesResolutionMismatch)
{
  // 848x480 / 87 度 -> f ~ 447。这一组是"匹配"的。
  EXPECT_TRUE(calibration::check_intrinsics_sane(447.0, 447.0, 848, 480).first);
  // 同一组内参套到 1920x1080 上：f/W 掉到 0.23，2D 框与 3D 点会整体错位 2.26 倍，
  // 而运行时一句话都不报 —— 这个检查就是为此存在的。
  EXPECT_FALSE(calibration::check_intrinsics_sane(447.0, 447.0, 1920, 1080).first);
  // fx/fy 差十倍通常是行/列填反：方件会被量成长方形。
  EXPECT_FALSE(calibration::check_intrinsics_sane(447.0, 44.7, 848, 480).first);
}

TEST(ExtrinsicsRoundTrip, RecoversGroundTruthFromSyntheticObservations)
{
  // 真值：相机装高 1.28 m、朝前下方（与 vision.yaml 的典型装法一致）。
  const Pose3 truth(Vec3(0.22, 0.0, 1.28), -M_PI / 2.0, 0.0, -M_PI / 2.0, "base_link");
  const tf::Transform base_to_camera =
    tf::Transform::from_rpy(truth.position, truth.roll, truth.pitch, truth.yaw);
  // 板在 base_link 下是单位位姿（平放在原点），所以"板在相机系"= camera<-base。
  const tf::Transform camera_to_board = base_to_camera.inverse();
  const std::array<double, 3> rpy = tf::rpy_from_matrix(camera_to_board.rotation);
  const Pose3 observation(
    camera_to_board.translation, rpy[0], rpy[1], rpy[2], "camera");

  // 6 帧完全一致的观测：解算器必须还原真值，且自检指标为零离散。
  const calibration::ExtrinsicsResult result =
    calibration::solve_camera_to_base(std::vector<Pose3>(6, observation));
  EXPECT_NEAR(result.translation.x, 0.22, 1e-6);
  EXPECT_NEAR(result.translation.y, 0.0, 1e-9);
  EXPECT_NEAR(result.translation.z, 1.28, 1e-6);
  EXPECT_NEAR(result.roll, -M_PI / 2.0, 1e-6);
  EXPECT_NEAR(result.yaw, -M_PI / 2.0, 1e-6);
  EXPECT_NEAR(result.rms_m, 0.0, 1e-9);
  EXPECT_NEAR(result.rotation_spread_deg, 0.0, 1e-6);
  // 6 帧 + 零离散 -> 判据通过（>=5 帧这条也算进来了）。
  EXPECT_TRUE(result.ok());
}

TEST(ExtrinsicsRoundTrip, EmptyInputIsExplicitFailure)
{
  // 没有样本时必须**显式失败**（n_samples=0 且指标为 inf），
  // 而不是返回一个全零的"看起来正常"的外参。
  const calibration::ExtrinsicsResult result = calibration::solve_camera_to_base({});
  EXPECT_EQ(result.n_samples, 0);
  EXPECT_FALSE(result.ok());
  EXPECT_TRUE(std::isinf(result.rms_m));
}

TEST(ExtrinsicsRoundTrip, SpreadGrowsWhenAFrameIsCorrupted)
{
  // 一帧被碰过的板：这堆旋转不再一致，rotation_spread_deg 必须涨起来 ——
  // 这是这套标定**唯一**能自证的指标。
  const tf::Transform truth =
    tf::Transform::from_rpy(Vec3(0.22, 0.0, 1.28), -M_PI / 2.0, 0.0, -M_PI / 2.0);
  const tf::Transform camera_to_board = truth.inverse();
  const std::array<double, 3> rpy = tf::rpy_from_matrix(camera_to_board.rotation);
  std::vector<Pose3> observations(5, Pose3(
      camera_to_board.translation, rpy[0], rpy[1], rpy[2], "camera"));
  observations.push_back(
    Pose3(camera_to_board.translation, rpy[0], rpy[1], rpy[2] + 0.05, "camera"));
  const calibration::ExtrinsicsResult result =
    calibration::solve_camera_to_base(observations);
  // 0.05 rad ~= 2.9 度，远超 1.0 度的判据。
  EXPECT_GT(result.rotation_spread_deg, 1.0);
  EXPECT_FALSE(result.ok());
}

TEST(ChessboardObjectPoints, RowMajorWithXFastest)
{
  // 顺序必须与 findChessboardCornersSB 的输出一致：先 x 后 y、逐行。
  // 顺序错了 calibrateCamera 仍然"能算出结果"，只是结果无意义。
  const std::vector<cv::Point3f> points =
    nvwa::bringup::chessboard_object_points(3, 2, 0.025);
  ASSERT_EQ(points.size(), 6U);
  EXPECT_FLOAT_EQ(points[0].x, 0.0F);
  EXPECT_FLOAT_EQ(points[0].y, 0.0F);
  EXPECT_FLOAT_EQ(points[1].x, 0.025F);
  EXPECT_FLOAT_EQ(points[1].y, 0.0F);
  EXPECT_FLOAT_EQ(points[2].x, 0.05F);
  EXPECT_FLOAT_EQ(points[2].y, 0.0F);
  // 第二行重新从 x=0 开始。
  EXPECT_FLOAT_EQ(points[3].x, 0.0F);
  EXPECT_FLOAT_EQ(points[3].y, 0.025F);
  // 板面是平面，z 恒为 0。
  for (const cv::Point3f & point : points) {
    EXPECT_FLOAT_EQ(point.z, 0.0F);
  }
}

TEST(MarkerObjectCorners, TopLeftTopRightBottomRightBottomLeft)
{
  // IPPE_SQUARE 把第 i 个物点与第 i 个像点配对；顺序错一位会得到
  // "看起来很合理但旋转了 90 度"的外参。
  const std::vector<cv::Point3f> corners = nvwa::bringup::marker_object_corners(0.08);
  ASSERT_EQ(corners.size(), 4U);
  EXPECT_FLOAT_EQ(corners[0].x, -0.04F);  // 左上
  EXPECT_FLOAT_EQ(corners[0].y, +0.04F);
  EXPECT_FLOAT_EQ(corners[1].x, +0.04F);  // 右上
  EXPECT_FLOAT_EQ(corners[1].y, +0.04F);
  EXPECT_FLOAT_EQ(corners[2].x, +0.04F);  // 右下
  EXPECT_FLOAT_EQ(corners[2].y, -0.04F);
  EXPECT_FLOAT_EQ(corners[3].x, -0.04F);  // 左下
  EXPECT_FLOAT_EQ(corners[3].y, -0.04F);
}

TEST(ArucoDictionary, WhitelistAndCaseInsensitive)
{
  EXPECT_TRUE(nvwa::bringup::aruco_dictionary_from_name("DICT_4X4_50").has_value());
  EXPECT_TRUE(nvwa::bringup::aruco_dictionary_from_name("dict_5x5_100").has_value());
  // 拼错字典名的后果是"检测不到板"，必须当场报错并给出可用名单。
  EXPECT_FALSE(nvwa::bringup::aruco_dictionary_from_name("DICT_9X9_99").has_value());
  EXPECT_FALSE(nvwa::bringup::aruco_dictionary_names().empty());
}

TEST(FakeOdomSample, StaticModeHoldsPosition)
{
  nvwa::bringup::FakeOdomOptions options;
  options.x = 0.5;
  options.y = -0.5;
  options.yaw = 0.1;
  for (const double elapsed : {0.0, 1.0, 100.0}) {
    const nvwa::bringup::OdomSample sample =
      nvwa::bringup::fake_odom_sample(options, elapsed);
    // 静止模式下位置恒定 -> 300 ms 后 I1 自动满足。
    EXPECT_DOUBLE_EQ(sample.x, 0.5);
    EXPECT_DOUBLE_EQ(sample.y, -0.5);
    EXPECT_DOUBLE_EQ(sample.yaw, 0.1);
  }
}

TEST(FakeOdomSample, DriftModeMovesEnoughToDefeatI1)
{
  nvwa::bringup::FakeOdomOptions options;
  options.drift = true;
  // 采样一个周期内的多时刻：最大位移必须达到 0.1 m 量级，
  // 否则 --drift 无法证明"I1 真的会拦住运动中的观测"。
  double max_offset = 0.0;
  for (int step = 0; step < 40; ++step) {
    const nvwa::bringup::OdomSample sample =
      nvwa::bringup::fake_odom_sample(options, step * 0.05);
    max_offset = std::max(max_offset, std::abs(sample.x));
  }
  EXPECT_NEAR(max_offset, 0.1, 1e-3);
  // 周期 2*pi/1.5 ~= 4.19 s：在 300 ms 的静止窗口里不会恰好停住。
  const nvwa::bringup::OdomSample early =
    nvwa::bringup::fake_odom_sample(options, 0.0);
  const nvwa::bringup::OdomSample later =
    nvwa::bringup::fake_odom_sample(options, 0.3);
  EXPECT_GT(std::abs(later.x - early.x), 0.01);
}

TEST(VisionConfigInstallation, VisionYamlIsInstalledNextToLaunch)
{
  // 参数中心的前提：launch 的默认 config_path 指向包内的 vision.yaml。
  // 这条一旦断了，launch 会在启动瞬间报"找不到配置文件"。
  const std::string path = config::resolve_config_path();
  EXPECT_TRUE(std::filesystem::exists(path)) << path;
  EXPECT_EQ(std::filesystem::path(path).filename().string(), "vision.yaml");
  // 顺带确认这份文件仍然能被完整解析（字段缺失/规则矛盾会在 validate 里抛）。
  const config::VisionConfig parsed = config::VisionConfig::from_yaml(path);
  EXPECT_NEAR(parsed.pedestal("central_base").rim_z_m, 1.70, 1e-9);
}

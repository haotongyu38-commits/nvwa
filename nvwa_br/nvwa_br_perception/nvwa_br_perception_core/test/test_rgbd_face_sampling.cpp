// P0-02：塔顶混色方向采样的证据边界。
//
// 覆盖三类断言：
// 1. 正常：同帧同步 + 点都在顶面平面半径内 → 通过，红蓝点数正确；
// 2. 边界：恰好等于容差/半径 → 通过；略超 → 拒绝；
// 3. 失效：时差超限、尺寸不一致、点数不足、单色、覆盖率不足、法向未知 → 明确原因码。
//
// 关键回归：相邻块/背景点即使颜色鲜明，也不得影响红→蓝方向。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/rgbd_face_sampling.hpp"

namespace
{
using nvwa::facts::TeamColor;
using nvwa::facts::Vec3;
using nvwa::facts::config::TopOrientationConfig;
using nvwa::perception::check_face_geometry_sync;
using nvwa::perception::check_rgbd_sync;
using nvwa::perception::ColoredPoint;
using nvwa::perception::collect_face_samples;
using nvwa::perception::FaceSampleOutcome;
using nvwa::perception::RgbdSyncCheck;

const Vec3 kUpNormal{0.0, 0.0, 1.0};
const Vec3 kFaceCenter{0.0, 0.0, 0.350};  // 塔顶层顶面高度

TopOrientationConfig loose_config()
{
  TopOrientationConfig config;
  config.min_face_points = 20;
  config.min_color_points = 8;
  config.min_color_coverage = 0.20;
  config.face_plane_tolerance_m = 0.010;
  config.face_edge_m = 0.200;
  config.face_edge_inset_m = 0.020;  // 半径上限 = 0.2*0.5*sqrt(2) - 0.02 ≈ 0.1214
  config.rgbd_sync_tolerance_s = 0.012;
  return config;
}

// 在顶面平面上生成一半红一半蓝的采样点（红在 -x，蓝在 +x）
std::vector<ColoredPoint> half_red_blue(int per_side, double z_offset = 0.0)
{
  std::vector<ColoredPoint> samples;
  for (int i = 0; i < per_side; ++i) {
    const double t = 0.01 + 0.02 * static_cast<double>(i % 5);
    samples.push_back(
      ColoredPoint{Vec3{-0.02 - t, t - 0.05, kFaceCenter.z + z_offset}, TeamColor::RED});
    samples.push_back(
      ColoredPoint{Vec3{0.02 + t, t - 0.05, kFaceCenter.z + z_offset}, TeamColor::BLUE});
  }
  return samples;
}
}  // namespace

// ---------------- RGB / Depth 同步 ----------------

TEST(RgbdSync, SameCaptureAccepted)
{
  const RgbdSyncCheck check = check_rgbd_sync(10.000, 1280, 960, 10.004, 1280, 960, loose_config());
  EXPECT_TRUE(check.ok) << check.reason;
  EXPECT_NEAR(check.skew_s, 0.004, 1e-9);
}

TEST(RgbdSync, SkewBeyondToleranceRejected)
{
  const RgbdSyncCheck check = check_rgbd_sync(10.000, 1280, 960, 10.050, 1280, 960, loose_config());
  EXPECT_FALSE(check.ok);
  EXPECT_EQ(check.reason, "RGBD_UNSYNCED");
}

TEST(RgbdSync, SkewExactlyAtToleranceAccepted)
{
  const RgbdSyncCheck check = check_rgbd_sync(10.000, 640, 480, 10.012, 640, 480, loose_config());
  EXPECT_TRUE(check.ok) << check.reason;
}

TEST(RgbdSync, SizeMismatchRejected)
{
  // 未配准的深度图：同名列行不对应同一方向
  const RgbdSyncCheck check = check_rgbd_sync(10.0, 1280, 960, 10.0, 640, 480, loose_config());
  EXPECT_FALSE(check.ok);
  EXPECT_EQ(check.reason, "RGBD_SIZE_MISMATCH");
}

TEST(RgbdSync, MissingOrInvalidRejected)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(check_rgbd_sync(nan, 1280, 960, 10.0, 1280, 960, loose_config()).reason,
            "RGBD_UNOBSERVED");
  EXPECT_EQ(check_rgbd_sync(10.0, 0, 0, 10.0, 0, 0, loose_config()).reason, "RGBD_UNOBSERVED");
}

TEST(RgbdSync, InvalidToleranceRejected)
{
  TopOrientationConfig config = loose_config();
  config.rgbd_sync_tolerance_s = 0.0;
  const RgbdSyncCheck check = check_rgbd_sync(10.0, 640, 480, 10.0, 640, 480, config);
  EXPECT_FALSE(check.ok);
  EXPECT_EQ(check.reason, "RGBD_SYNC_TOLERANCE_INVALID");
}

// ---------------- 顶面点采样 ----------------

TEST(FaceSampling, OnFaceSamplesAccepted)
{
  const FaceSampleOutcome outcome =
    collect_face_samples(kUpNormal, kFaceCenter, half_red_blue(10), loose_config());
  ASSERT_TRUE(outcome.ok) << outcome.reason;
  EXPECT_EQ(outcome.red_points.size(), 10U);
  EXPECT_EQ(outcome.blue_points.size(), 10U);
  EXPECT_EQ(outcome.face_points, 20);
  EXPECT_NEAR(outcome.color_coverage, 1.0, 1e-9);
}

TEST(FaceSampling, EdgeInsetNoLongerExcludesRimPoints)
{
  // 语义变更（审查项 9）：内缩量**不再**缩小几何上界。
  //
  // 改造前上限 = 半对角线(141 mm) - 内缩(20 mm) = 121 mm，而真实方脸的顶点就在
  // 141 mm —— 内缩把四个角判成了面外（9x9 均匀采样实测 162 个真实点只收下 138 个，
  // 即丢掉 15% 的点）。法向给不出顶面的绕法向转角，任何径向内缩都无法区分
  // "角" 与 "面外"。
  //
  // 代价是四个角的三角区会多收一点"共面但在面外"的点，最大到半边长的 1.41 倍。
  // 这条测试把这个取舍写成可执行断言。
  std::vector<ColoredPoint> samples = half_red_blue(10);
  samples.push_back(ColoredPoint{Vec3{0.092, 0.092, kFaceCenter.z}, TeamColor::RED});  // r≈0.130
  const FaceSampleOutcome outcome =
    collect_face_samples(kUpNormal, kFaceCenter, samples, loose_config());
  ASSERT_TRUE(outcome.ok) << outcome.reason;
  EXPECT_EQ(outcome.face_points, 21) << "r=130mm 的点在半对角线界内，必须收下";
  EXPECT_GT(outcome.max_in_plane_radius_m, 0.120)
    << "面内半径要如实反映收进了边沿点";
}

TEST(FaceSampling, BackgroundPointsIgnored)
{
  std::vector<ColoredPoint> samples = half_red_blue(10);
  // 平面下方 60 mm 的大片背景红点（远多于顶面点）
  for (int i = 0; i < 200; ++i) {
    samples.push_back(ColoredPoint{Vec3{-0.05, 0.0, kFaceCenter.z - 0.060}, TeamColor::RED});
  }
  const FaceSampleOutcome outcome =
    collect_face_samples(kUpNormal, kFaceCenter, samples, loose_config());
  ASSERT_TRUE(outcome.ok) << outcome.reason;
  // 关键回归：背景点不得进入红蓝统计，否则方向会被拉向背景
  EXPECT_EQ(outcome.face_points, 20);
  EXPECT_EQ(outcome.red_points.size(), 10U);
  EXPECT_EQ(outcome.blue_points.size(), 10U);
}

TEST(FaceSampling, PointExactlyOnPlaneToleranceAccepted)
{
  std::vector<ColoredPoint> samples = half_red_blue(10, 0.010);
  const FaceSampleOutcome outcome =
    collect_face_samples(kUpNormal, kFaceCenter, samples, loose_config());
  EXPECT_TRUE(outcome.ok) << outcome.reason;
}

TEST(FaceSampling, PointJustBeyondPlaneToleranceRejected)
{
  std::vector<ColoredPoint> samples = half_red_blue(10, 0.011);
  const FaceSampleOutcome outcome =
    collect_face_samples(kUpNormal, kFaceCenter, samples, loose_config());
  EXPECT_FALSE(outcome.ok);
  EXPECT_EQ(outcome.reason, "FACE_TOO_FEW_POINTS");
}

TEST(FaceSampling, TooFewFacePointsRejected)
{
  const FaceSampleOutcome outcome =
    collect_face_samples(kUpNormal, kFaceCenter, half_red_blue(2), loose_config());
  EXPECT_FALSE(outcome.ok);
  EXPECT_EQ(outcome.reason, "FACE_TOO_FEW_POINTS");
}

TEST(FaceSampling, SingleColorRejected)
{
  std::vector<ColoredPoint> samples;
  // 全部落在顶面半径内（0.1214），避免因点数不足触发别的分支
  for (int i = 0; i < 30; ++i) {
    samples.push_back(ColoredPoint{Vec3{0.006 * i - 0.09, 0.0, kFaceCenter.z}, TeamColor::RED});
  }
  const FaceSampleOutcome outcome =
    collect_face_samples(kUpNormal, kFaceCenter, samples, loose_config());
  EXPECT_FALSE(outcome.ok);
  EXPECT_EQ(outcome.reason, "COLOR_POINTS_LOW");
}

TEST(FaceSampling, LowColorCoverageRejected)
{
  std::vector<ColoredPoint> samples = half_red_blue(8);
  // 大量落在顶面上但颜色未分类的点（反光/阴影）
  for (int i = 0; i < 200; ++i) {
    samples.push_back(ColoredPoint{Vec3{0.0, 0.0, kFaceCenter.z}, TeamColor::UNKNOWN});
  }
  const FaceSampleOutcome outcome =
    collect_face_samples(kUpNormal, kFaceCenter, samples, loose_config());
  EXPECT_FALSE(outcome.ok);
  EXPECT_EQ(outcome.reason, "COLOR_COVERAGE_LOW");
}

TEST(FaceSampling, UnknownNormalRejected)
{
  const FaceSampleOutcome outcome = collect_face_samples(
    Vec3{0.0, 0.0, 0.0}, kFaceCenter, half_red_blue(10), loose_config());
  EXPECT_FALSE(outcome.ok);
  EXPECT_EQ(outcome.reason, "FACE_NORMAL_UNKNOWN");
}

TEST(FaceSampling, EmptySamplesRejected)
{
  const FaceSampleOutcome outcome =
    collect_face_samples(kUpNormal, kFaceCenter, {}, loose_config());
  EXPECT_FALSE(outcome.ok);
  EXPECT_EQ(outcome.reason, "FACE_NO_SAMPLES");
}

// 倾斜顶面：法向不再是 +Z，证据边界仍应成立
TEST(FaceSampling, TiltedFaceSupported)
{
  const Vec3 normal = Vec3{0.2, 0.0, 1.0}.normalized();
  // 面内正交基：u 与 v 都垂直于法向，偏移必须沿这两个方向才真的落在平面上
  const Vec3 u = (Vec3{1.0, 0.0, 0.0} - normal.scale(normal.x)).normalized();
  const Vec3 v = normal.cross(u).normalized();
  std::vector<ColoredPoint> samples;
  for (int i = 0; i < 10; ++i) {
    const double t = 0.005 + 0.01 * static_cast<double>(i % 5);
    for (double side : {-1.0, 1.0}) {
      const Vec3 offset = u.scale(side * (0.02 + t)).scale(1.0);
      samples.push_back(ColoredPoint{
        kFaceCenter + offset + v.scale(t - 0.03),
        side < 0 ? TeamColor::RED : TeamColor::BLUE});
    }
  }
  const FaceSampleOutcome outcome =
    collect_face_samples(normal, kFaceCenter, samples, loose_config());
  EXPECT_TRUE(outcome.ok) << outcome.reason;
}

// ---------------- UNKNOWN 颜色（审查项 8）----------------
// 采集端**不得**把 UNKNOWN 丢弃：它可能只是反光/阴影/过渡带，几何是好的。
// 丢掉会让顶面可用点数与覆盖率的分母一起缩水，明明看见整个面却报点数不足。

namespace {
std::vector<ColoredPoint> build_face_points(int count, TeamColor color)
{
  std::vector<ColoredPoint> samples;
  for (int index = 0; index < count; ++index) {
    const double x = -0.05 + 0.002 * (index % 50);
    const double y = -0.04 + 0.002 * (index / 50);
    samples.push_back(ColoredPoint{Vec3{x, y, 0.0}, color});
  }
  return samples;
}
}  // namespace

TEST(RgbdFaceSampling, UnknownColoredPointsCountTowardGeometry)
{
  // 红 50 + 蓝 50 + UNKNOWN 200：面点数门限（120）只有把 UNKNOWN 计入才够，
  // 而颜色统计仍然只有那 100 个真实着色的点。
  std::vector<ColoredPoint> samples = build_face_points(50, TeamColor::RED);
  const std::vector<ColoredPoint> blue = build_face_points(50, TeamColor::BLUE);
  const std::vector<ColoredPoint> unknown = build_face_points(200, TeamColor::UNKNOWN);
  samples.insert(samples.end(), blue.begin(), blue.end());
  samples.insert(samples.end(), unknown.begin(), unknown.end());
  auto config = loose_config();
  config.min_face_points = 120;   // 100 个着色点不够，必须算上 UNKNOWN
  config.min_color_points = 40;
  config.min_color_coverage = 0.05;
  const auto outcome = collect_face_samples(Vec3{0.0, 0.0, 1.0}, Vec3{0.0, 0.0, 0.0}, samples, config);
  EXPECT_TRUE(outcome.ok) << outcome.reason;
  EXPECT_EQ(outcome.face_points, 300);
  EXPECT_EQ(outcome.red_points.size(), 50U) << 'UNKNOWN 不能进红/蓝统计';
  EXPECT_EQ(outcome.blue_points.size(), 50U);
}

TEST(RgbdFaceSampling, UnknownPointsDiluteColorCoverageHonestly)
{
  // 覆盖率 = (红+蓝)/面点数：UNKNOWN 计入分母，于是"只认得出 20%"会如实报低。
  std::vector<ColoredPoint> samples = build_face_points(60, TeamColor::RED);
  const std::vector<ColoredPoint> blue = build_face_points(60, TeamColor::BLUE);
  const std::vector<ColoredPoint> unknown = build_face_points(240, TeamColor::UNKNOWN);
  samples.insert(samples.end(), blue.begin(), blue.end());
  samples.insert(samples.end(), unknown.begin(), unknown.end());
  auto config = loose_config();
  config.min_color_points = 40;
  config.min_color_coverage = 0.20;  // 实际覆盖率 120/360 = 33% 仍通过
  const auto outcome = collect_face_samples(Vec3{0.0, 0.0, 1.0}, Vec3{0.0, 0.0, 0.0}, samples, config);
  ASSERT_TRUE(outcome.ok) << outcome.reason;
  EXPECT_NEAR(outcome.color_coverage, 120.0 / 360.0, 1e-9);

  auto strict = config;
  strict.min_color_coverage = 0.50;  // 提高到 50% 就必须失败
  const auto strict_outcome =
    collect_face_samples(Vec3{0.0, 0.0, 1.0}, Vec3{0.0, 0.0, 0.0}, samples, strict);
  EXPECT_FALSE(strict_outcome.ok);
  EXPECT_EQ(strict_outcome.reason, "COLOR_COVERAGE_LOW");
}

TEST(RgbdFaceSampling, AllUnknownStillReportsColorPointsLow)
{
  // 全 UNKNOWN：几何够，但没有任何颜色事实 -> 必须明确说颜色不足，不能编方向。
  const std::vector<ColoredPoint> samples = build_face_points(300, TeamColor::UNKNOWN);
  const auto outcome = collect_face_samples(
    Vec3{0.0, 0.0, 1.0}, Vec3{0.0, 0.0, 0.0}, samples, loose_config());
  EXPECT_FALSE(outcome.ok);
  EXPECT_EQ(outcome.reason, "COLOR_POINTS_LOW");
  EXPECT_EQ(outcome.face_points, 300);
}

// ---------------- 真实方脸的几何边界（审查项 9）----------------
// 这一组不碰深度/配准，只回答一个几何问题：一个真实的 200x200 顶面，
// 在各种倾角下，边界函数会不会误拒真实面内点、或者放进多远的点。

namespace {
// 由倾角构造法向与面内正交基（u = 沿面的一条边，v = 另一条边）
struct FaceFrame
{
  Vec3 normal;
  Vec3 u;
  Vec3 v;
};

FaceFrame make_face_frame(double tilt_deg, double yaw_deg)
{
  const double pi = 3.14159265358979323846;
  const double tilt = tilt_deg * pi / 180.0;
  const double yaw = yaw_deg * pi / 180.0;
  // 未倾斜时法向 = +z；绕 y 轴倾 tilt，再绕 z 轴转 yaw
  const Vec3 n0{std::sin(tilt), 0.0, std::cos(tilt)};
  FaceFrame frame;
  frame.normal = Vec3{
    std::cos(yaw) * n0.x - std::sin(yaw) * n0.y,
    std::sin(yaw) * n0.x + std::cos(yaw) * n0.y,
    n0.z};
  // u 取面内一个与法向正交的方向
  const Vec3 seed{std::cos(tilt), 0.0, -std::sin(tilt)};
  frame.u = Vec3{
    std::cos(yaw) * seed.x - std::sin(yaw) * seed.y,
    std::sin(yaw) * seed.x + std::cos(yaw) * seed.y,
    seed.z};
  frame.v = frame.normal.cross(frame.u);
  return frame;
}

// 在边长为 edge 的方脸上铺网格点（含四条边），中心在原点
std::vector<ColoredPoint> square_face(const FaceFrame & frame, double edge, int per_side,
  TeamColor color = TeamColor::RED)
{
  std::vector<ColoredPoint> samples;
  const double half = edge * 0.5;
  for (int i = 0; i < per_side; ++i) {
    const double a = -half + edge * static_cast<double>(i) / static_cast<double>(per_side - 1);
    for (int j = 0; j < per_side; ++j) {
      const double b =
        -half + edge * static_cast<double>(j) / static_cast<double>(per_side - 1);
      samples.push_back(ColoredPoint{
        frame.u.scale(a) + frame.v.scale(b), color});
    }
  }
  return samples;
}
}  // namespace

TEST(RgbdFaceSampling, RealSquareFaceIsNeverRejectedAtAnyTilt)
{
  // 外接圆的作用就是"永不误拒真实面内点"。四种倾角 × 两种转角都要成立。
  const double tilts[] = {0.0, 15.0, 30.0, 45.0};
  const double yaws[] = {0.0, 37.0};
  for (double tilt : tilts) {
    for (double yaw : yaws) {
      const FaceFrame frame = make_face_frame(tilt, yaw);
      std::vector<ColoredPoint> samples = square_face(frame, 0.200, 9, TeamColor::RED);
      const std::vector<ColoredPoint> blue = square_face(frame, 0.200, 9, TeamColor::BLUE);
      samples.insert(samples.end(), blue.begin(), blue.end());
      auto config = loose_config();
      config.min_face_points = 20;
      config.min_color_points = 8;
      config.min_color_coverage = 0.10;
      const auto outcome = collect_face_samples(
        frame.normal, Vec3{0.0, 0.0, 0.0}, samples, config);
      EXPECT_TRUE(outcome.ok) << 'tilt=' << tilt << ' yaw=' << yaw << ' -> ' << outcome.reason;
      EXPECT_EQ(outcome.face_points, 162) << 'tilt=' << tilt << ' yaw=' << yaw;
    }
  }
}

TEST(RgbdFaceSampling, HalfDiagonalCornerIsInsideTheBound)
{
  // 真实方脸的四个顶点正好在半对角线上：内缩量把它们拉进界内（距中心略小于上界）
  const FaceFrame frame = make_face_frame(0.0, 0.0);
  const double half_diagonal = 0.200 * 0.5 * std::sqrt(2.0);  // 141.4 mm
  std::vector<ColoredPoint> samples;
  for (int index = 0; index < 4; ++index) {
    const double sx = (index & 1) ? 1.0 : -1.0;
    const double sy = (index & 2) ? 1.0 : -1.0;
    samples.push_back(ColoredPoint{
      frame.u.scale(sx * 0.100) + frame.v.scale(sy * 0.100), TeamColor::RED});
    samples.push_back(ColoredPoint{
      frame.u.scale(sx * 0.100) + frame.v.scale(sy * 0.100), TeamColor::BLUE});
  }
  const auto outcome = collect_face_samples(
    frame.normal, Vec3{0.0, 0.0, 0.0}, samples, loose_config());
  EXPECT_EQ(outcome.face_points, 8);
  EXPECT_NEAR(outcome.max_in_plane_radius_m, half_diagonal, 1e-9)
    << '顶点应恰好落在半对角线半径上';
}

TEST(RgbdFaceSampling, PointsBeyondCircumscribedRadiusAreRejected)
{
  const FaceFrame frame = make_face_frame(0.0, 0.0);
  std::vector<ColoredPoint> samples = square_face(frame, 0.200, 5);
  // 半径上界 = 0.2*0.5*sqrt(2) ≈ 0.1414；放一个 0.150 的点出去
  samples.push_back(ColoredPoint{frame.u.scale(0.150), TeamColor::RED});
  auto config = loose_config();
  config.min_color_points = 1;
  const auto outcome = collect_face_samples(
    frame.normal, Vec3{0.0, 0.0, 0.0}, samples, config);
  EXPECT_LE(outcome.max_in_plane_radius_m, 0.1415);
}

TEST(RgbdFaceSampling, KnownOverAcceptanceInTheCornerTrianglesIsPinned)
{
  // 已知代价：外接圆放得进"面外但共面"的点。
  // 沿 +u 方向 0.115 m 已经在 200 mm 方脸之外（半边长只有 0.100），但仍在上界内。
  // 这条测试把它钉成**已知且接受**的行为 —— 相邻塔若恰好共面且这么近就会混进来，
  // 归属必须靠 tower_affiliation 之类的结构事实再挡一层（当前无人订阅）。
  const FaceFrame frame = make_face_frame(0.0, 0.0);
  std::vector<ColoredPoint> samples;
  samples.push_back(ColoredPoint{frame.u.scale(0.115), TeamColor::RED});
  samples.push_back(ColoredPoint{frame.v.scale(0.115), TeamColor::BLUE});
  auto config = loose_config();
  config.min_face_points = 1;
  config.min_color_points = 1;
  config.min_color_coverage = 0.10;
  const auto outcome = collect_face_samples(
    frame.normal, Vec3{0.0, 0.0, 0.0}, samples, config);
  EXPECT_EQ(outcome.face_points, 2)
    << '外接圆的已知代价：共面、距中心 115 mm 的点会被收下';
  EXPECT_GT(outcome.max_in_plane_radius_m, 0.100);
}

TEST(RgbdFaceSampling, PartialViewIsVisibleThroughInPlaneRadius)
{
  // 只看到面心一小块：点数与覆盖率都够，但半径远小于半对角线 —— 必须能被发现
  const FaceFrame frame = make_face_frame(0.0, 0.0);
  std::vector<ColoredPoint> samples = square_face(frame, 0.040, 5, TeamColor::RED);
  const std::vector<ColoredPoint> blue = square_face(frame, 0.040, 5, TeamColor::BLUE);
  samples.insert(samples.end(), blue.begin(), blue.end());
  const auto outcome = collect_face_samples(
    frame.normal, Vec3{0.0, 0.0, 0.0}, samples, loose_config());
  ASSERT_TRUE(outcome.ok) << outcome.reason;
  EXPECT_LT(outcome.max_in_plane_radius_m, 0.030)
    << '只采到 40 mm 见方就该报出很小的面内半径';
  EXPECT_LT(outcome.max_in_plane_radius_m, 0.1414 * 0.5);
}

TEST(RgbdFaceSampling, InsetMustNotShrinkTheGeometricBound)
{
  // 内缩量若被扣在外接圆上，会把真实方脸的四个角判成面外
  // （9x9 网格实测：162 个真实点只收下 138 个）。这条测试把 inset 钉成
  // "不影响几何上界"，防止有人把它加回半径公式。
  const FaceFrame frame = make_face_frame(0.0, 0.0);
  std::vector<ColoredPoint> samples = square_face(frame, 0.200, 9, TeamColor::RED);
  const std::vector<ColoredPoint> blue = square_face(frame, 0.200, 9, TeamColor::BLUE);
  samples.insert(samples.end(), blue.begin(), blue.end());
  auto config = loose_config();
  config.min_face_points = 20;
  config.min_color_points = 8;
  config.min_color_coverage = 0.10;
  const auto baseline = collect_face_samples(
    frame.normal, Vec3{0.0, 0.0, 0.0}, samples, config);
  auto huge_inset = config;
  huge_inset.face_edge_inset_m = 0.090;  // 极端值：若参与运算，半径会缩到 51 mm
  const auto with_inset = collect_face_samples(
    frame.normal, Vec3{0.0, 0.0, 0.0}, samples, huge_inset);
  EXPECT_EQ(baseline.face_points, with_inset.face_points)
    << '内缩量不得影响几何上界';
  EXPECT_DOUBLE_EQ(baseline.max_in_plane_radius_m, with_inset.max_in_plane_radius_m);
}

// ---------------- 顶面几何与 RGB-D 的时间一致性（R3.2）----------------

TEST(FaceGeometrySync, SameCaptureIsAccepted)
{
  const auto check = check_face_geometry_sync(100.000, 100.004, 100.002, 0.012);
  EXPECT_TRUE(check.ok) << check.reason;
  EXPECT_NEAR(check.skew_s, 0.004, 1e-9);
}

TEST(FaceGeometrySync, GeometryFromAnotherFrameIsRejected)
{
  // 几何用 100.000 的深度，着色用的是 100.200 的回调快照：不是同一帧。
  const auto check = check_face_geometry_sync(100.000, 100.200, 100.001, 0.012);
  EXPECT_FALSE(check.ok);
  EXPECT_EQ(check.reason, std::string("FACE_GEOMETRY_RGBD_UNSYNCED"));
  EXPECT_NEAR(check.skew_s, 0.200, 1e-9);
}

TEST(FaceGeometrySync, DepthFarFromGeometryIsRejected)
{
  const auto check = check_face_geometry_sync(100.000, 100.003, 100.050, 0.012);
  EXPECT_FALSE(check.ok);
  EXPECT_EQ(check.reason, std::string("FACE_GEOMETRY_RGBD_UNSYNCED"));
}

TEST(FaceGeometrySync, MissingStampIsNeverTreatedAsZeroSkew)
{
  const auto check = check_face_geometry_sync(100.000, std::nan(""), 100.001, 0.012);
  EXPECT_FALSE(check.ok);
  EXPECT_EQ(check.reason, std::string("FACE_TIME_INVALID"));

  const auto zero = check_face_geometry_sync(0.0, 100.0, 100.0, 0.012);
  EXPECT_FALSE(zero.ok) << "0 是未初始化，不是合法采集时刻";
  EXPECT_EQ(zero.reason, std::string("FACE_TIME_INVALID"));
}

TEST(FaceGeometrySync, ToleranceIsRespectedNotAssumed)
{
  // 容差是配置项，不许在实现里写死一个"总能过"的数。
  const auto strict = check_face_geometry_sync(100.000, 100.020, 100.000, 0.012);
  const auto loose = check_face_geometry_sync(100.000, 100.020, 100.000, 0.050);
  EXPECT_FALSE(strict.ok);
  EXPECT_TRUE(loose.ok);
}

// Logo 几何模型：关键点映射的校验与"能不能测距"的判定。
//
// 这里的重点是**不虚构尺寸**：
//   * 尺寸没填（全 0 或跨度太小）→ metric_ready=false，reason=METRIC_SIZE_MISSING；
//   * 点近共线 → metric_ready=false，reason=DEGENERATE_MODEL；
//   * 编号重复/断号/越界 → 配置错误，直接拒绝启动（return false）。
// 也就是说"配错了"和"还不能测距"是两件不同的事，不能混成一个 false。
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "nvwa_tr_servo/logo_model.hpp"

namespace
{
using nvwa::servo::build_logo_model;
using nvwa::servo::LogoLandmark;
using nvwa::servo::LogoModel;
using nvwa::servo::LogoModelConfig;

LogoModelConfig make_config()
{
  LogoModelConfig config;
  config.expected_keypoints = 8;
  config.min_span_m = 0.02;
  config.min_hull_area_m2 = 1e-4;
  return config;
}

std::vector<LogoLandmark> eight_points()
{
  return {
    {0, -0.100, -0.050},
    {1, 0.100, -0.050},
    {2, 0.100, 0.050},
    {3, -0.100, 0.050},
    {4, -0.050, 0.000},
    {5, 0.050, 0.000},
    {6, 0.000, -0.030},
    {7, 0.000, 0.030},
  };
}
}  // namespace

TEST(LogoModelTest, AcceptsWellFormedMetricModel)
{
  LogoModel model;
  std::string error;
  ASSERT_TRUE(build_logo_model(eight_points(), 5, make_config(), model, error)) << error;

  EXPECT_TRUE(model.metric_ready);
  EXPECT_TRUE(model.reason.empty());
  EXPECT_EQ(model.landmarks.size(), 8U);
  EXPECT_EQ(model.reference_id, 5);
  EXPECT_NEAR(model.reference_x_m, 0.050, 1e-12);
  EXPECT_NEAR(model.reference_y_m, 0.000, 1e-12);
  // 最大两两距离 = 外框对角
  EXPECT_NEAR(model.span_m, std::hypot(0.200, 0.100), 1e-9);
  // 凸包面积 = 外框面积
  EXPECT_NEAR(model.hull_area_m2, 0.200 * 0.100, 1e-9);
}

// 关键点列表乱序也必须被排序成"下标 == id"
TEST(LogoModelTest, SortsLandmarksById)
{
  std::vector<LogoLandmark> shuffled = eight_points();
  std::swap(shuffled[0], shuffled[7]);
  std::swap(shuffled[2], shuffled[4]);

  LogoModel model;
  std::string error;
  ASSERT_TRUE(build_logo_model(shuffled, 5, make_config(), model, error)) << error;

  for (std::size_t i = 0; i < model.landmarks.size(); ++i) {
    EXPECT_EQ(model.landmarks[i].id, static_cast<int>(i));
  }
  EXPECT_NEAR(model.reference_x_m, 0.050, 1e-12);
}

// 尺寸全部填 0 → 结构合法但不能测距
TEST(LogoModelTest, ZeroSizedModelIsNotMetricReady)
{
  std::vector<LogoLandmark> zeroed;
  for (int i = 0; i < 8; ++i) {
    zeroed.push_back(LogoLandmark{i, 0.0, 0.0});
  }

  LogoModel model;
  std::string error;
  ASSERT_TRUE(build_logo_model(zeroed, 0, make_config(), model, error)) << error;

  EXPECT_FALSE(model.metric_ready);
  EXPECT_EQ(model.reason, "DEGENERATE_MODEL");  // 凸包面积为 0 优先命中
}

// 图案很小（毫米级）→ 跨度低于下限，视为"尺寸没量"
TEST(LogoModelTest, TinyModelIsNotMetricReady)
{
  std::vector<LogoLandmark> tiny = eight_points();
  for (LogoLandmark & item : tiny) {
    item.x_m *= 0.005;  // 0.2 m -> 1 mm
    item.y_m *= 0.005;
  }

  // 把凸包面积下限放宽到 0，让"尺寸没量"这一条独立地成为唯一失败原因 ——
  // 否则 1 mm 图案同时触发 DEGENERATE_MODEL，测的就不是 span 判据了。
  LogoModelConfig config = make_config();
  config.min_hull_area_m2 = 0.0;

  LogoModel model;
  std::string error;
  ASSERT_TRUE(build_logo_model(tiny, 0, config, model, error)) << error;

  EXPECT_FALSE(model.metric_ready);
  EXPECT_EQ(model.reason, "METRIC_SIZE_MISSING");
  EXPECT_LT(model.span_m, config.min_span_m);
}

// 近共线的模型解不出平面位姿 → 不允许测距
TEST(LogoModelTest, CollinearModelIsDegenerate)
{
  std::vector<LogoLandmark> collinear;
  for (int i = 0; i < 8; ++i) {
    collinear.push_back(LogoLandmark{i, -0.1 + 0.03 * i, 0.0});
  }

  LogoModel model;
  std::string error;
  ASSERT_TRUE(build_logo_model(collinear, 0, make_config(), model, error)) << error;

  EXPECT_FALSE(model.metric_ready);
  EXPECT_EQ(model.reason, "DEGENERATE_MODEL");
}

// 没有配参考点：能测距，但水平误差只能退回 bbox 中心（显式提示）
TEST(LogoModelTest, MissingReferenceIsReportedButMetric)
{
  LogoModel model;
  std::string error;
  ASSERT_TRUE(build_logo_model(eight_points(), -1, make_config(), model, error)) << error;

  EXPECT_TRUE(model.metric_ready);
  EXPECT_EQ(model.reason, "NO_REFERENCE");
  EXPECT_FALSE(model.has_reference());
  EXPECT_TRUE(std::isnan(model.reference_x_m));
}

// ---- 以下都是"配置本身有害"，必须拒绝启动 ----

TEST(LogoModelTest, RejectsDuplicateIds)
{
  std::vector<LogoLandmark> points = eight_points();
  points[3].id = 2;

  LogoModel model;
  std::string error;
  EXPECT_FALSE(build_logo_model(points, 0, make_config(), model, error));
  EXPECT_NE(error.find("重复"), std::string::npos) << error;
}

TEST(LogoModelTest, RejectsIdGap)
{
  std::vector<LogoLandmark> points = eight_points();
  points[3].id = 9;  // 断号 + 越界

  LogoModel model;
  std::string error;
  EXPECT_FALSE(build_logo_model(points, 0, make_config(), model, error));
  EXPECT_FALSE(error.empty());
}

TEST(LogoModelTest, RejectsTooFewPoints)
{
  // 注意：不能写 eight_points().begin() 与 eight_points().begin()+3 —— 那是**两个不同**的
  // 临时 vector，迭代器来自不同容器，是 UB（这里当场抛了异常）。先落地再取。
  const std::vector<LogoLandmark> all = eight_points();
  std::vector<LogoLandmark> points(all.begin(), all.begin() + 3);

  LogoModel model;
  std::string error;
  EXPECT_FALSE(build_logo_model(points, 0, make_config(), model, error));
  EXPECT_NE(error.find("至少"), std::string::npos) << error;
}

// 关键点数与训练时的 kpt_shape 不一致 → 映射是错的，必须拒绝
TEST(LogoModelTest, RejectsCountMismatchWithTraining)
{
  LogoModelConfig config = make_config();
  config.expected_keypoints = 4;  // 训练是 4 点，配置给了 8 个坐标

  LogoModel model;
  std::string error;
  EXPECT_FALSE(build_logo_model(eight_points(), 0, config, model, error));
  EXPECT_NE(error.find("kpt_shape"), std::string::npos) << error;
}

TEST(LogoModelTest, RejectsNonFiniteCoordinate)
{
  std::vector<LogoLandmark> points = eight_points();
  points[2].x_m = std::nan("");

  LogoModel model;
  std::string error;
  EXPECT_FALSE(build_logo_model(points, 0, make_config(), model, error));
  EXPECT_NE(error.find("有限"), std::string::npos) << error;
}

TEST(LogoModelTest, RejectsReferenceOutOfRange)
{
  LogoModel model;
  std::string error;
  EXPECT_FALSE(build_logo_model(eight_points(), 8, make_config(), model, error));
  EXPECT_NE(error.find("reference_id"), std::string::npos) << error;
}

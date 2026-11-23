// 真模型冒烟：把"预处理器是否与训练一致"这件事钉在测试里。
//
// 为什么要这条用例：字母盒/通道序/归一化/解码布局，任意一处写错都会让网络**照样输出**
// 一堆"看起来合理"的数字（例如把某个坐标当置信度读出来 634），于是检测框全错却全部过滤
// 通过。纯数学单测抓不到这种错，只有拿真模型比"参考实现的结果"才抓得到。
//
// 运行条件（缺一即 SKIP）：
//   1. 环境变量 MEIC_SERVO_MODEL 指向已部署的 ONNX；
//   2. 环境变量 MEIC_SERVO_TEST_IMAGE 指向一张含 logo 的图；
//   3. 环境变量 MEIC_SERVO_EXPECT_BOX="score,x1,y1,x2,y2" 给出参考实现的期望值
//      （用 ultralytics 在**同一张图、同一模型**上跑出来，填进来即可）。
//
// 例：
//   MEIC_SERVO_MODEL=.../models/logo_yolo.onnx
//   MEIC_SERVO_TEST_IMAGE=/path/meic_00001.jpg
//   MEIC_SERVO_EXPECT_BOX="0.928711,245.125,296.000,440.500,538.000"
//   colcon test --packages-select nvwa_tr_servo
#include <gtest/gtest.h>

#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/core.hpp>

#include "nvwa_tr_servo/logo_detector.hpp"

namespace
{
std::vector<double> parse_csv(const char * text)
{
  std::vector<double> values;
  std::stringstream stream(text);
  std::string item;
  while (std::getline(stream, item, ',')) {
    values.push_back(std::stod(item));
  }
  return values;
}
}  // namespace

TEST(LogoDetectorModelTest, MatchesReferenceImplementation)
{
  const char * model = std::getenv("MEIC_SERVO_MODEL");
  const char * image = std::getenv("MEIC_SERVO_TEST_IMAGE");
  const char * expected = std::getenv("MEIC_SERVO_EXPECT_BOX");
  if (model == nullptr || image == nullptr || expected == nullptr) {
    GTEST_SKIP() << "未设置 MEIC_SERVO_MODEL / MEIC_SERVO_TEST_IMAGE / MEIC_SERVO_EXPECT_BOX";
  }
  const std::vector<double> reference = parse_csv(expected);
  ASSERT_EQ(reference.size(), 5U) << "期望格式：score,x1,y1,x2,y2";

  nvwa::servo::LogoDetector::Config config;
  config.model_path = model;
  config.input_size = 640;
  config.class_names = {"MEIC_logo"};
  config.postproc.conf_threshold = 0.25F;
  nvwa::servo::LogoDetector detector;
  std::string error;
  ASSERT_TRUE(detector.load(config, error)) << error;

  cv::Mat frame = cv::imread(image);
  ASSERT_FALSE(frame.empty()) << "读不到图像：" << image;

  const auto detections = detector.detect(frame);
  ASSERT_FALSE(detections.empty()) << "模型在这张图上应当检出一个 logo";
  const auto & best = detections.front();
  // 容差取 2 px / 5e-3：
  //   * 我们的 letterbox 与 Ultralytics 的 round 规则可能差半个像素；
  //   * 该模型是 FP16 导出，OpenCV 以 FP32 前向会带来极小的数值差。
  EXPECT_NEAR(best.score, reference[0], 5e-3);
  EXPECT_NEAR(best.box.x1, reference[1], 2.0);
  EXPECT_NEAR(best.box.y1, reference[2], 2.0);
  EXPECT_NEAR(best.box.x2, reference[3], 2.0);
  EXPECT_NEAR(best.box.y2, reference[4], 2.0);
  EXPECT_EQ(detector.last_stats().rejected_out_of_range, 0)
    << "有越界置信度：说明输出布局或类别数与模型不匹配";
  EXPECT_GT(detector.last_inference_ms(), 0.0);
}

// 图像消息转换的单测：深度单位换算、行 padding、编码分派。
//
// 这些用例防的是采集里最贵的一类事故：
// * 把 16UC1 的毫米当成米 -> 深度整体错 1000 倍，3D 点飞到 1000 m 外，
//   而**采集时一切看起来正常**（图能存、meta.yaml 也写了）；
// * 忽略 Image.step 的行 padding -> 图像整幅斜切，深度与彩色不再逐像素对齐；
// * 把 rgb8 当 bgr8 -> 红蓝互换，色度阈值整组失效。
#include <gtest/gtest.h>

#include <cstring>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "nvwa_br_bringup/image_helpers.hpp"

namespace
{
using nvwa::bringup::to_bgr8;
using nvwa::bringup::to_depth_meters;
using nvwa::bringup::to_mono8;
using nvwa::bringup::valid_depth_ratio;

sensor_msgs::msg::Image make_image(
  const std::string & encoding, int width, int height, std::size_t bytes_per_pixel,
  std::size_t padding_per_row = 0)
{
  sensor_msgs::msg::Image message;
  message.encoding = encoding;
  message.width = static_cast<std::uint32_t>(width);
  message.height = static_cast<std::uint32_t>(height);
  message.step = static_cast<std::uint32_t>(width * bytes_per_pixel + padding_per_row);
  message.data.assign(static_cast<std::size_t>(message.step) * static_cast<std::size_t>(height), 0);
  message.is_bigendian = false;
  return message;
}
}  // namespace

TEST(DepthMeters, SixteenBitIsMillimetres)
{
  const int width = 2;
  const int height = 2;
  sensor_msgs::msg::Image message = make_image("16UC1", width, height, 2);
  const std::uint16_t values[4] = {1000, 1500, 2000, 2500};  // 毫米
  std::memcpy(message.data.data(), values, sizeof(values));

  cv::Mat depth;
  std::string error;
  ASSERT_TRUE(to_depth_meters(message, depth, error)) << error;
  ASSERT_EQ(depth.type(), CV_32FC1);
  // 1000 mm -> 1.0 m：这一步错了就是 1000 倍的错，且不会在别处报错。
  EXPECT_FLOAT_EQ(depth.at<float>(0, 0), 1.0F);
  EXPECT_FLOAT_EQ(depth.at<float>(0, 1), 1.5F);
  EXPECT_FLOAT_EQ(depth.at<float>(1, 0), 2.0F);
  EXPECT_FLOAT_EQ(depth.at<float>(1, 1), 2.5F);
}

TEST(DepthMeters, ThirtyTwoBitFloatIsAlreadyMetres)
{
  sensor_msgs::msg::Image message = make_image("32FC1", 1, 2, 4);
  const float values[2] = {0.75F, 3.5F};
  std::memcpy(message.data.data(), values, sizeof(values));

  cv::Mat depth;
  std::string error;
  ASSERT_TRUE(to_depth_meters(message, depth, error)) << error;
  EXPECT_FLOAT_EQ(depth.at<float>(0, 0), 0.75F);
  EXPECT_FLOAT_EQ(depth.at<float>(1, 0), 3.5F);
}

TEST(DepthMeters, RespectsRowPadding)
{
  // ROS 的 Image 允许行尾 padding。忽略 step 会让第二行整体错位。
  const int width = 2;
  const int height = 2;
  const std::size_t padding = 6;
  sensor_msgs::msg::Image message = make_image("16UC1", width, height, 2, padding);
  const std::uint16_t row0[2] = {100, 200};
  const std::uint16_t row1[2] = {300, 400};
  std::memcpy(message.data.data(), row0, sizeof(row0));
  std::memcpy(message.data.data() + message.step, row1, sizeof(row1));

  cv::Mat depth;
  std::string error;
  ASSERT_TRUE(to_depth_meters(message, depth, error)) << error;
  EXPECT_FLOAT_EQ(depth.at<float>(0, 0), 0.1F);
  EXPECT_FLOAT_EQ(depth.at<float>(0, 1), 0.2F);
  EXPECT_FLOAT_EQ(depth.at<float>(1, 0), 0.3F);
  EXPECT_FLOAT_EQ(depth.at<float>(1, 1), 0.4F);
}

TEST(DepthMeters, RejectsUnknownEncodingAndEmptyMessage)
{
  sensor_msgs::msg::Image message = make_image("16SC1", 2, 2, 2);
  cv::Mat depth;
  std::string error;
  EXPECT_FALSE(to_depth_meters(message, depth, error));
  EXPECT_NE(error.find("16SC1"), std::string::npos);

  sensor_msgs::msg::Image empty;
  empty.encoding = "16UC1";
  EXPECT_FALSE(to_depth_meters(empty, depth, error));
  EXPECT_FALSE(error.empty());
}

TEST(BgrConversion, SwapsRedAndBlueForRgbEncoding)
{
  sensor_msgs::msg::Image message = make_image("rgb8", 1, 1, 3);
  // rgb8 的 (255, 0, 0) 是纯红；转成 BGR 后必须是 (0, 0, 255)。
  message.data[0] = 255;
  message.data[1] = 0;
  message.data[2] = 0;

  cv::Mat bgr;
  std::string error;
  ASSERT_TRUE(to_bgr8(message, bgr, error)) << error;
  ASSERT_EQ(bgr.type(), CV_8UC3);
  EXPECT_EQ(static_cast<int>(bgr.at<cv::Vec3b>(0, 0)[0]), 0);
  EXPECT_EQ(static_cast<int>(bgr.at<cv::Vec3b>(0, 0)[2]), 255);
}

TEST(BgrConversion, OwnsItsMemorySoFramesOutliveTheMessage)
{
  // 现场工具会把帧缓存到回调之外（"按一下存一帧"）。如果只持有 message->data 的视图，
  // 消息一释放就指向已回收内存，存出来是花屏。
  sensor_msgs::msg::Image message = make_image("bgr8", 1, 1, 3);
  message.data[0] = 10;
  message.data[1] = 20;
  message.data[2] = 30;
  cv::Mat bgr;
  std::string error;
  ASSERT_TRUE(to_bgr8(message, bgr, error)) << error;
  message.data.assign(message.data.size(), 0);
  EXPECT_EQ(static_cast<int>(bgr.at<cv::Vec3b>(0, 0)[1]), 20);
}

TEST(MonoConversion, ConvertsColourToGrey)
{
  sensor_msgs::msg::Image message = make_image("bgr8", 1, 1, 3);
  cv::Mat mono;
  std::string error;
  ASSERT_TRUE(to_mono8(message, mono, error)) << error;
  EXPECT_EQ(mono.type(), CV_8UC1);
}

TEST(ValidDepthRatio, CountsOnlyPointsInsideRange)
{
  cv::Mat depth(2, 2, CV_32FC1);
  depth.at<float>(0, 0) = 0.0F;   // 结构光失效（0 表示无读数）
  depth.at<float>(0, 1) = 0.5F;   // 有效
  depth.at<float>(1, 0) = 1.2F;   // 有效
  depth.at<float>(1, 1) = 9.9F;   // 太远
  // 有效区间 (0.10, 4.00)，2/4 = 0.5
  EXPECT_NEAR(valid_depth_ratio(depth, 0.10, 4.00), 0.5, 1e-9);
  EXPECT_DOUBLE_EQ(valid_depth_ratio(cv::Mat(), 0.1, 4.0), 0.0);
}

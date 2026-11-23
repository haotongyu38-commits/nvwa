// Pose 解码：letterbox 往返、关键点质量、布局与属性数校验。
//
// 这里造的是**手工构造的张量**，形状与 Ultralytics Pose 导出一致
// （1, 4+nc+3k, N）。不依赖任何 onnx 模型 —— 解码器是纯计算，应当能脱离模型单测。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "nvwa_tr_servo/pose_decode.hpp"

namespace
{
using nvwa::servo::decode_yolo_pose;
using nvwa::servo::Letterbox;
using nvwa::servo::make_letterbox;
using nvwa::servo::PoseDecodeConfig;
using nvwa::servo::PoseDecodeStats;

constexpr int kClasses = 1;
constexpr int kKeypoints = 8;
constexpr int kAttrs = 4 + kClasses + 3 * kKeypoints;

PoseDecodeConfig make_config()
{
  PoseDecodeConfig config;
  config.num_classes = kClasses;
  config.keypoint_count = kKeypoints;
  config.conf_threshold = 0.25F;
  config.keypoint_conf_threshold = 0.30F;
  config.iou_threshold = 0.45F;
  config.max_detections = 32;
  config.class_filter = -1;
  return config;
}

std::vector<float> make_tensor(int candidates)
{
  return std::vector<float>(static_cast<std::size_t>(kAttrs) * candidates, 0.0F);
}

float & at(std::vector<float> & data, int attribute, int candidate)
{
  return data[static_cast<std::size_t>(candidate) * kAttrs + attribute];
}

void write_candidate(
  std::vector<float> & data, int candidates, int candidate, double cx, double cy, double w,
  double h, float score, double kx0, double ky0, double step, float kpt_score = 0.9F)
{
  at(data, 0, candidate) = static_cast<float>(cx);
  at(data, 1, candidate) = static_cast<float>(cy);
  at(data, 2, candidate) = static_cast<float>(w);
  at(data, 3, candidate) = static_cast<float>(h);
  at(data, 4, candidate) = score;
  for (int k = 0; k < kKeypoints; ++k) {
    at(data, 5 + 3 * k + 0, candidate) = static_cast<float>(kx0 + step * k);
    at(data, 5 + 3 * k + 1, candidate) = static_cast<float>(ky0 + step * k);
    at(data, 5 + 3 * k + 2, candidate) = kpt_score;
  }
}
}  // namespace

TEST(PoseDecodeTest, AttributeCountMatchesPoseLayout)
{
  EXPECT_EQ(nvwa::servo::pose_attribute_count(make_config()), kAttrs);
  // 3 类 4 点：4 + 3 + 12 = 19
  PoseDecodeConfig config = make_config();
  config.num_classes = 3;
  config.keypoint_count = 4;
  EXPECT_EQ(nvwa::servo::pose_attribute_count(config), 19);
}

// 属性数与配置不符时必须整体拒绝，而不是"猜一个布局"
TEST(PoseDecodeTest, RejectsAttributeMismatch)
{
  // 按 detect 的属性数（4+1=5）造张量，却用 Pose 配置去解
  const int wrong_attrs = 5;
  const int candidates = 4;
  std::vector<float> data(static_cast<std::size_t>(wrong_attrs) * candidates, 0.1F);

  PoseDecodeStats stats;
  const auto detections = decode_yolo_pose(
    data.data(), wrong_attrs, candidates, make_config(),
    make_letterbox(640, 480, 640, 640), &stats);

  EXPECT_TRUE(detections.empty());
  EXPECT_EQ(stats.attribute_mismatch, 1);
}

// 640x480 -> 640x640：scale=1，上下各补 80 px
TEST(PoseDecodeTest, LetterboxRoundTripForBoxAndKeypoints)
{
  const Letterbox box = make_letterbox(640, 480, 640, 640);
  EXPECT_DOUBLE_EQ(box.scale_x, 1.0);
  EXPECT_DOUBLE_EQ(box.scale_y, 1.0);
  EXPECT_DOUBLE_EQ(box.pad_x, 0.0);
  EXPECT_DOUBLE_EQ(box.pad_y, 80.0);

  const int candidates = 1;
  std::vector<float> data = make_tensor(candidates);
  // 网络输入坐标：中心 (320, 240+80=320)，100x50 的框
  // 8 个关键点排成 4 行 2 列，落在有效区域内
  write_candidate(data, candidates, 0, 320.0, 320.0, 100.0, 50.0, 0.9F, 300.0, 300.0, 6.0);

  PoseDecodeStats stats;
  const auto detections = decode_yolo_pose(
    data.data(), candidates, kAttrs, make_config(), box, &stats);

  ASSERT_EQ(detections.size(), 1U);
  EXPECT_EQ(stats.kept, 1);
  EXPECT_EQ(detections[0].keypoints.size(), static_cast<std::size_t>(kKeypoints));

  // 框：网络输入 (270..370, 295..345) -> 原图 y 减 80
  EXPECT_NEAR(detections[0].box.x1, 270.0, 1e-6);
  EXPECT_NEAR(detections[0].box.y1, 215.0, 1e-6);
  EXPECT_NEAR(detections[0].box.x2, 370.0, 1e-6);
  EXPECT_NEAR(detections[0].box.y2, 265.0, 1e-6);

  // 关键点 0 在 (300,300) -> 原图 (300, 220)
  EXPECT_NEAR(detections[0].keypoints[0].u, 300.0, 1e-6);
  EXPECT_NEAR(detections[0].keypoints[0].v, 220.0, 1e-6);
  EXPECT_TRUE(detections[0].keypoints[0].usable());
  // 关键点 7 相对 0 平移 7*6
  EXPECT_NEAR(detections[0].keypoints[7].u, 342.0, 1e-6);
  EXPECT_NEAR(detections[0].keypoints[7].v, 262.0, 1e-6);
}

// 分数偏低的关键点置 NaN，而不是给个 0 坐标
TEST(PoseDecodeTest, LowScoreKeypointBecomesNaN)
{
  const int candidates = 1;
  std::vector<float> data = make_tensor(candidates);
  write_candidate(
    data, candidates, 0, 320.0, 320.0, 100.0, 50.0, 0.9F, 300.0, 300.0, 6.0, /*kpt_score=*/0.1F);

  const auto detections = decode_yolo_pose(
    data.data(), candidates, kAttrs, make_config(), make_letterbox(640, 480, 640, 640));

  ASSERT_EQ(detections.size(), 1U);
  for (const auto & keypoint : detections[0].keypoints) {
    EXPECT_FALSE(keypoint.usable());
    EXPECT_TRUE(std::isnan(keypoint.u));
    EXPECT_TRUE(std::isnan(keypoint.v));
  }
}

// 落在 letterbox 补边里的关键点不是真实像素，必须剔除并计数
TEST(PoseDecodeTest, KeypointInPaddingIsRejected)
{
  const int candidates = 1;
  std::vector<float> data = make_tensor(candidates);
  // 关键点从 y=10 起，第 0 个点在上补边里（pad_y = 80）
  write_candidate(data, candidates, 0, 320.0, 320.0, 100.0, 50.0, 0.9F, 320.0, 10.0, 40.0);

  PoseDecodeStats stats;
  const auto detections = decode_yolo_pose(
    data.data(), candidates, kAttrs, make_config(), make_letterbox(640, 480, 640, 640), &stats);

  ASSERT_EQ(detections.size(), 1U);
  EXPECT_GT(stats.keypoints_in_padding, 0);
  EXPECT_FALSE(detections[0].keypoints[0].usable());
}

// 转置布局 (1, N, A) 也必须能解，且结果与未转置一致
TEST(PoseDecodeTest, TransposedLayoutGivesSameResult)
{
  const int candidates = 1;
  const Letterbox box = make_letterbox(640, 480, 640, 640);

  std::vector<float> attrs_first = make_tensor(candidates);
  write_candidate(
    attrs_first, candidates, 0, 320.0, 320.0, 100.0, 50.0, 0.9F, 300.0, 300.0, 6.0);

  // 转置成 (1, N, A)
  std::vector<float> candidates_first(static_cast<std::size_t>(kAttrs) * candidates, 0.0F);
  for (int candidate = 0; candidate < candidates; ++candidate) {
    for (int attribute = 0; attribute < kAttrs; ++attribute) {
      candidates_first[static_cast<std::size_t>(attribute) * candidates + candidate] =
        at(attrs_first, attribute, candidate);
    }
  }

  const auto a = decode_yolo_pose(attrs_first.data(), kAttrs, candidates, make_config(), box);
  const auto b = decode_yolo_pose(candidates_first.data(), candidates, kAttrs, make_config(), box);

  ASSERT_EQ(a.size(), 1U);
  ASSERT_EQ(b.size(), 1U);
  EXPECT_NEAR(a[0].box.x1, b[0].box.x1, 1e-6);
  EXPECT_NEAR(a[0].keypoints[3].v, b[0].keypoints[3].v, 1e-6);
}

// NMS：同一位置两个框只留分数高的那个
TEST(PoseDecodeTest, NmsKeepsBestOfOverlapping)
{
  const int candidates = 2;
  std::vector<float> data = make_tensor(candidates);
  write_candidate(data, candidates, 0, 320.0, 320.0, 100.0, 50.0, 0.9F, 300.0, 300.0, 6.0);
  write_candidate(data, candidates, 1, 322.0, 321.0, 100.0, 50.0, 0.5F, 300.0, 300.0, 6.0);

  const auto detections = decode_yolo_pose(
    data.data(), candidates, kAttrs, make_config(), make_letterbox(640, 480, 640, 640));

  ASSERT_EQ(detections.size(), 1U);
  EXPECT_NEAR(detections[0].score, 0.9F, 1e-6);
}

// 低于整体置信度门限的候选直接丢掉
TEST(PoseDecodeTest, LowConfidenceCandidateIsDropped)
{
  const int candidates = 1;
  std::vector<float> data = make_tensor(candidates);
  write_candidate(data, candidates, 0, 320.0, 320.0, 100.0, 50.0, 0.10F, 300.0, 300.0, 6.0);

  const auto detections = decode_yolo_pose(
    data.data(), candidates, kAttrs, make_config(), make_letterbox(640, 480, 640, 640));
  EXPECT_TRUE(detections.empty());
}

// 置信度 >1 说明类别数/布局不匹配，必须计数告警（这正是现场最难查的一类）
TEST(PoseDecodeTest, OutOfRangeScoreIsCounted)
{
  const int candidates = 1;
  std::vector<float> data = make_tensor(candidates);
  write_candidate(data, candidates, 0, 320.0, 320.0, 100.0, 50.0, 1.5F, 300.0, 300.0, 6.0);

  PoseDecodeStats stats;
  const auto detections = decode_yolo_pose(
    data.data(), candidates, kAttrs, make_config(), make_letterbox(640, 480, 640, 640), &stats);

  EXPECT_TRUE(detections.empty());
  EXPECT_EQ(stats.rejected_out_of_range, 1);
}

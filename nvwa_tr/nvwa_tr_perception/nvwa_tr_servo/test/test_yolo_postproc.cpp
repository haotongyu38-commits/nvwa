// YOLO 后处理单测：两种布局、NMS、阈值、letterbox 逆映射、脏数据。
#include <gtest/gtest.h>

#include <vector>

#include "nvwa_tr_servo/geometry.hpp"
#include "nvwa_tr_servo/yolo_postproc.hpp"

using nvwa::servo::BBoxPx;
using nvwa::servo::Letterbox;
using nvwa::servo::PostprocConfig;
using nvwa::servo::decode_yolo;
using nvwa::servo::iou;
using nvwa::servo::make_letterbox;
using nvwa::servo::suppress;

namespace
{
std::vector<float> make_output(int attrs, int candidates)
{
  return std::vector<float>(static_cast<size_t>(attrs) * static_cast<size_t>(candidates), 0.0F);
}

void set_detection(
  std::vector<float> & buffer, int attrs, int candidates, int candidate,
  float cx, float cy, float w, float h, int class_id, float score)
{
  auto at = [&](int attribute) -> float & {
      return buffer[static_cast<size_t>(attribute) * static_cast<size_t>(candidates) +
                    static_cast<size_t>(candidate)];
    };
  (void)attrs;
  at(0) = cx;
  at(1) = cy;
  at(2) = w;
  at(3) = h;
  at(4 + class_id) = score;
}
}  // namespace

TEST(PostprocTest, DecodesAttributesInRowsLayout)
{
  const int attrs = 4 + 1;      // 1 个类别
  const int candidates = 16;
  std::vector<float> buffer = make_output(attrs, candidates);
  set_detection(buffer, attrs, candidates, 2, 320.0F, 240.0F, 100.0F, 60.0F, 0, 0.9F);

  PostprocConfig config;
  const Letterbox box = make_letterbox(640, 480, 640, 640);
  const auto detections = decode_yolo(buffer.data(), attrs, candidates, config, box);
  ASSERT_EQ(detections.size(), 1U);
  EXPECT_EQ(detections[0].class_id, 0);
  EXPECT_NEAR(detections[0].score, 0.9F, 1e-6);
  EXPECT_NEAR(detections[0].box.width(), 100.0, 1e-6);
  EXPECT_NEAR(detections[0].box.height(), 60.0, 1e-6);
}

TEST(PostprocTest, DecodesAttributesInColumnsLayout)
{
  // 转置布局：(候选, 属性)，属性数 5 < 候选数 32 -> 由维度推断为 [cand][attr]
  const int attrs = 5;
  const int candidates = 32;
  std::vector<float> buffer(static_cast<size_t>(attrs) * candidates, 0.0F);
  const int candidate = 3;
  buffer[candidate * attrs + 0] = 400.0F;
  buffer[candidate * attrs + 1] = 300.0F;
  buffer[candidate * attrs + 2] = 80.0F;
  buffer[candidate * attrs + 3] = 40.0F;
  buffer[candidate * attrs + 4] = 0.75F;

  PostprocConfig config;
  const Letterbox box = make_letterbox(640, 480, 640, 640);
  const auto detections = decode_yolo(buffer.data(), candidates, attrs, config, box);
  ASSERT_EQ(detections.size(), 1U);
  EXPECT_NEAR(detections[0].box.width(), 80.0, 1e-6);
  EXPECT_NEAR(detections[0].score, 0.75F, 1e-6);
}

TEST(PostprocTest, ConfidenceThresholdFilters)
{
  // 候选数必须大于属性数：布局判定靠"属性数远小于候选数"（真实模型是 84 vs 8400）
  const int attrs = 5;
  const int candidates = 16;
  std::vector<float> buffer = make_output(attrs, candidates);
  set_detection(buffer, attrs, candidates, 0, 320.0F, 240.0F, 50.0F, 50.0F, 0, 0.10F);

  PostprocConfig config;
  config.conf_threshold = 0.25F;
  const Letterbox box = make_letterbox(640, 480, 640, 640);
  EXPECT_TRUE(decode_yolo(buffer.data(), attrs, candidates, config, box).empty());

  config.conf_threshold = 0.05F;
  EXPECT_EQ(decode_yolo(buffer.data(), attrs, candidates, config, box).size(), 1U);
}

TEST(PostprocTest, ClassFilterKeepsOnlyRequestedClass)
{
  const int attrs = 4 + 2;  // 两个类别
  const int candidates = 16;
  std::vector<float> buffer = make_output(attrs, candidates);
  set_detection(buffer, attrs, candidates, 0, 100.0F, 100.0F, 40.0F, 40.0F, 0, 0.8F);
  set_detection(buffer, attrs, candidates, 1, 300.0F, 300.0F, 40.0F, 40.0F, 1, 0.9F);

  PostprocConfig config;
  config.class_filter = 1;
  const Letterbox box = make_letterbox(640, 480, 640, 640);
  const auto detections = decode_yolo(buffer.data(), attrs, candidates, config, box);
  ASSERT_EQ(detections.size(), 1U);
  EXPECT_EQ(detections[0].class_id, 1);
}

TEST(PostprocTest, NmsSuppressesOverlappingBoxes)
{
  const int attrs = 5;
  const int candidates = 16;
  std::vector<float> buffer = make_output(attrs, candidates);
  set_detection(buffer, attrs, candidates, 0, 320.0F, 240.0F, 100.0F, 100.0F, 0, 0.9F);
  set_detection(buffer, attrs, candidates, 1, 322.0F, 241.0F, 100.0F, 100.0F, 0, 0.8F);  // 重叠
  set_detection(buffer, attrs, candidates, 2, 100.0F, 100.0F, 100.0F, 100.0F, 0, 0.7F);  // 独立

  PostprocConfig config;
  config.iou_threshold = 0.45F;
  const Letterbox box = make_letterbox(640, 480, 640, 640);
  const auto detections = decode_yolo(buffer.data(), attrs, candidates, config, box);
  ASSERT_EQ(detections.size(), 2U);
  EXPECT_NEAR(detections[0].score, 0.9F, 1e-6);   // 保留高分
  EXPECT_NEAR(detections[1].score, 0.7F, 1e-6);
}

TEST(PostprocTest, LetterboxIsAppliedToBoxes)
{
  // 848x480 进 640x640：y 方向有 ~139 px 补边，逆映射后 y 要减掉补边再除缩放
  const int attrs = 5;
  const int candidates = 16;
  std::vector<float> buffer = make_output(attrs, candidates);
  const Letterbox box = make_letterbox(848, 480, 640, 640);
  // 网络输入坐标：(320, 320) 是补边区域内 -> 原图 y = (320-139)/0.7547 ≈ 240
  set_detection(buffer, attrs, candidates, 0, 320.0F, 320.0F, 75.0F, 75.0F, 0, 0.9F);

  PostprocConfig config;
  const auto detections = decode_yolo(buffer.data(), attrs, candidates, config, box);
  ASSERT_EQ(detections.size(), 1U);
  EXPECT_NEAR((detections[0].box.y1 + detections[0].box.y2) / 2.0, 240.0, 1.5);
  EXPECT_NEAR((detections[0].box.x1 + detections[0].box.x2) / 2.0, 424.0, 1.5);
}

TEST(PostprocTest, DirtyValuesAreIgnored)
{
  const int attrs = 5;
  const int candidates = 12;
  std::vector<float> buffer = make_output(attrs, candidates);
  set_detection(buffer, attrs, candidates, 0, NAN, 240.0F, 50.0F, 50.0F, 0, 0.9F);   // NaN 中心
  set_detection(buffer, attrs, candidates, 1, 320.0F, 240.0F, -5.0F, 50.0F, 0, 0.9F); // 负尺寸
  set_detection(buffer, attrs, candidates, 2, 320.0F, 240.0F, 50.0F, 50.0F, 0, NAN);  // NaN 分数

  PostprocConfig config;
  const Letterbox box = make_letterbox(640, 480, 640, 640);
  EXPECT_TRUE(decode_yolo(buffer.data(), attrs, candidates, config, box).empty());
  // 空指针/非法尺寸不得崩溃
  EXPECT_TRUE(decode_yolo(nullptr, attrs, candidates, config, box).empty());
  EXPECT_TRUE(decode_yolo(buffer.data(), 0, 0, config, box).empty());
}

TEST(PostprocTest, IouOfIdenticalBoxesIsOne)
{
  const BBoxPx box{0.0, 0.0, 10.0, 10.0};
  EXPECT_NEAR(iou(box, box), 1.0, 1e-12);
  const BBoxPx disjoint{100.0, 100.0, 110.0, 110.0};
  EXPECT_NEAR(iou(box, disjoint), 0.0, 1e-12);
  const BBoxPx half{5.0, 0.0, 15.0, 10.0};  // 交集 50，并集 150
  EXPECT_NEAR(iou(box, half), 1.0 / 3.0, 1e-9);
}

TEST(PostprocTest, SuppressHonoursMaxDetections)
{
  std::vector<nvwa::servo::Detection> detections;
  for (int index = 0; index < 5; ++index) {
    nvwa::servo::Detection detection;
    detection.class_id = 0;
    detection.score = 0.9F - 0.1F * static_cast<float>(index);
    detection.box = BBoxPx{index * 100.0, 0.0, index * 100.0 + 10.0, 10.0};
    detections.push_back(detection);
  }
  EXPECT_EQ(suppress(detections, 0.45F, 2).size(), 2U);
}

// 回归用例：用**真实内存布局**（1, 5, 8400 行主序，与官方 YOLO11 导出一致）构造两个框，
// 断言解码结果与写入值一致。这条用例专门防"布局写反"——那种错误会产出
// "数值看起来合理但全错"的框，上机表现为伺服对着空气转。
TEST(PostprocTest, RealRowMajorLayoutRoundTrip)
{
  const int attrs = 5;          // 4 + nc(1)
  const int candidates = 8400;  // 与 YOLO11 一致
  std::vector<float> buffer = make_output(attrs, candidates);

  // 两个写入位置必须是 (属性, 候选) 的行主序：下标 = attr * candidates + cand
  auto set = [&](int attribute, int candidate, float value) {
      buffer[static_cast<size_t>(attribute) * candidates + static_cast<size_t>(candidate)] = value;
    };
  const int first = 8291;   // 高分框
  set(0, first, 320.0F);
  set(1, first, 240.0F);
  set(2, first, 100.0F);
  set(3, first, 80.0F);
  set(4, first, 0.93F);
  const int second = 17;    // 低分框，且与前者不重叠
  set(0, second, 100.0F);
  set(1, second, 100.0F);
  set(2, second, 40.0F);
  set(3, second, 40.0F);
  set(4, second, 0.55F);

  PostprocConfig config;
  const Letterbox box = make_letterbox(640, 480, 640, 640);
  nvwa::servo::DecodeStats stats;
  const auto detections = decode_yolo(buffer.data(), attrs, candidates, config, box, &stats);
  ASSERT_EQ(detections.size(), 2U);
  EXPECT_NEAR(detections[0].score, 0.93F, 1e-6);
  EXPECT_NEAR(detections[0].box.width(), 100.0, 1e-6);
  EXPECT_NEAR(detections[1].score, 0.55F, 1e-6);
  EXPECT_EQ(stats.rejected_out_of_range, 0) << "不应有越界置信度";
}

// 回归用例：置信度越界的候选必须被丢弃并计数。
// 触发场景：模型是多类别而配置只声明了 1 个类名，或后端按错误布局解读输出。
TEST(PostprocTest, OutOfRangeScoreIsRejectedAndCounted)
{
  const int attrs = 5;
  const int candidates = 64;
  std::vector<float> buffer = make_output(attrs, candidates);
  auto set = [&](int attribute, int candidate, float value) {
      buffer[static_cast<size_t>(attribute) * candidates + static_cast<size_t>(candidate)] = value;
    };
  set(0, 3, 634.0F);  // 典型症状：坐标值被当成置信度读出来
  set(1, 3, 633.0F);
  set(2, 3, 500.0F);
  set(3, 3, 500.0F);
  set(4, 3, 634.5F);

  PostprocConfig config;
  const Letterbox box = make_letterbox(640, 480, 640, 640);
  nvwa::servo::DecodeStats stats;
  const auto detections = decode_yolo(buffer.data(), attrs, candidates, config, box, &stats);
  EXPECT_TRUE(detections.empty());
  EXPECT_EQ(stats.rejected_out_of_range, 1);
}

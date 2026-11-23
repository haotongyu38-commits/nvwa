// 塔顶方向采样的**接线守卫**（审查项 8）。
//
// 纯函数层的边界（平面带、半径、红蓝点数、覆盖率）由
// nvwa_br_perception_core/test/test_rgbd_face_sampling.cpp 覆盖；这里只盯住
// node.cpp 里那段采样循环有没有把 UNKNOWN 颜色的像素提前丢掉。
//
// 改造前的小循环里有 `if (color != RED && color != BLUE) continue;`：
// 反光/阴影/红蓝过渡带虽然颜色判不出来，但几何是好的；丢掉它们会让
// 顶面可用点数和覆盖率的**分母**一起缩水，明明看见整个面却报点数不足，
// 而且样本被静默偏向"颜色最饱和的那一小块"。
#include <fstream>
#include <sstream>
#include <string>

#include <gtest/gtest.h>

namespace {
std::string read_source(const std::string & name)
{
  const std::string path = std::string(PACKAGE_SOURCE_DIR) + "/" + name;
  std::ifstream stream(path);
  EXPECT_TRUE(stream.good()) << "读不到源码：" << path;
  std::stringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}
}  // namespace

TEST(TopOrientationWiring, SamplingLoopDoesNotDropUnknownColoredPixels)
{
  const std::string source = read_source("src/node.cpp");
  EXPECT_NE(source.find("classify(rgb)"), std::string::npos)
    << "采样循环里应当仍在做颜色分类";
  // 这条就是被禁掉的那行；一旦回来，几何分母又开始被偷偷缩小。
  EXPECT_EQ(source.find("color != common::TeamColor::RED && color != common::TeamColor::BLUE"),
    std::string::npos)
    << "UNKNOWN 颜色的像素不得在进入 collect_face_samples() 之前被丢弃";
}

TEST(TopOrientationWiring, UnknownColorDecisionIsDocumented)
{
  // 行为改动必须有据可查：注释里要写明 UNKNOWN 计入几何但不进红蓝统计。
  const std::string source = read_source("src/node.cpp");
  EXPECT_NE(source.find("UNKNOWN 交给"), std::string::npos)
    << "删掉注释会让人再把 UNKNOWN 过滤加回来";
}

// ---------------------------------------------------------------------------
// R3.2：观测时间一致性（接线守卫）
//
// 纯函数行为由 core 的两个测试覆盖：
//   test_pipeline.cpp::PipelineTimeContract.*
//   test_rgbd_face_sampling.cpp::FaceGeometrySync.*
// 这里只盯住 node.cpp 有没有把**采集时刻**真的传下去。
// ---------------------------------------------------------------------------

TEST(ObservationTimeWiring, TopFaceUsesCaptureStampNotProcessingTime)
{
  const std::string source = read_source("src/node.cpp");
  // 采集时刻必须来自 base_points() 输出的 stamp，并经 make_observation_time 组装
  EXPECT_NE(source.find("observe_top_face(piece.id, roi, angle, time, probe)"), std::string::npos)
    << "顶面观测必须传 ObservationTime，而不是裸的处理时刻";
  EXPECT_EQ(source.find("observe_top_face(piece.id, roi, angle, now, probe)"), std::string::npos)
    << "改造前这里是处理时刻 now —— 事实会永远显示'刚刚采集'";
}

TEST(ObservationTimeWiring, HoleAndBallAlsoUseObservationTime)
{
  const std::string source = read_source("src/node.cpp");
  EXPECT_EQ(source.find("observe_hole(request.zone, rim, angle, now_s())"), std::string::npos)
    << "孔位观测不得再用 now_s() 当观测时刻";
  EXPECT_EQ(source.find("request.zone, surface, now_s()"), std::string::npos)
    << "球落座观测不得再用 now_s() 当观测时刻";
  // 三处观测都应当出现时间契约组装
  int count = 0;
  std::size_t at = source.find("make_observation_time(");
  while (at != std::string::npos) {
    ++count;
    at = source.find("make_observation_time(", at + 1);
  }
  EXPECT_GE(count, 4) << "顶面/孔位/球/在位塔顶都应组装观测时间，实际 " << count << " 处";
}

TEST(ObservationTimeWiring, TopOrientationVerifiesGeometryRgbdSync)
{
  const std::string source = read_source("src/node.cpp");
  EXPECT_NE(source.find("check_face_geometry_sync("), std::string::npos)
    << "着色前必须验证'拟合几何的那一帧'与'取颜色的那一帧'同源";
  EXPECT_NE(source.find("double geometry_observed_at_s"), std::string::npos)
    << "publish_top_orientation 必须显式接收几何采集时刻";
  // 几何与 RGB-D 不同源时必须显式失效，而不是继续推算翻转方向
  EXPECT_NE(source.find("publish_top_orientation_invalid(slot_id, geometry_sync.reason)"),
    std::string::npos);
}

#include "nvwa_change_detector/tower_change_detector.hpp"

#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

using nvwa::tracking::TowerObservation;
using nvwa::world::ChangeThresholds;
using nvwa::world::Verdict;
using nvwa::world::compare_towers;

namespace
{
TowerObservation make_observation()
{
  TowerObservation observation;
  observation.valid = true;
  observation.confidence = 0.9;
  observation.source_level = 2;
  observation.n_layers = 2;
  observation.color_order = "RB";
  observation.top_face = "R";
  observation.observed_at_s = 10.0;
  observation.pose.translation_m = {{1.0, 0.5, 0.6}};
  observation.pose.yaw_rad = 0.0;
  return observation;
}
}  // namespace

TEST(TowerChangeDetector, IdenticalObservationsAreUnchanged) {
  const auto reference = make_observation();
  const auto observed = make_observation();
  const auto report = compare_towers(reference, observed);
  EXPECT_EQ(report.structure, Verdict::kUnchanged);
  EXPECT_EQ(report.position, Verdict::kUnchanged);
  EXPECT_EQ(report.top_face, Verdict::kUnchanged);
  EXPECT_FALSE(report.any_changed);
  EXPECT_TRUE(report.all_known);
}

TEST(TowerChangeDetector, StructureChangeIsDetectedSeparately) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.color_order = "RR";
  observed.n_layers = 2;
  const auto report = compare_towers(reference, observed);
  EXPECT_EQ(report.structure, Verdict::kChanged);
  // 结构变了不代表位置/塔顶也变了：三项必须各归各
  EXPECT_EQ(report.position, Verdict::kUnchanged);
  EXPECT_EQ(report.top_face, Verdict::kUnchanged);
}

TEST(TowerChangeDetector, PositionWithinThresholdIsUnchanged) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.pose.translation_m = {{1.010, 0.5, 0.6}};  // 10 mm < 15 mm
  const auto report = compare_towers(reference, observed);
  EXPECT_EQ(report.position, Verdict::kUnchanged);
  EXPECT_EQ(report.structure, Verdict::kUnchanged);
}

TEST(TowerChangeDetector, PositionBeyondThresholdIsChanged) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.pose.translation_m = {{1.0, 0.53, 0.6}};  // 30 mm > 15 mm
  const auto report = compare_towers(reference, observed);
  EXPECT_EQ(report.position, Verdict::kChanged);
  EXPECT_TRUE(report.any_changed);
}

TEST(TowerChangeDetector, YawChangeBeyondThresholdIsChanged) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.pose.yaw_rad = 0.10;  // 0.10 rad > 0.05 rad
  EXPECT_EQ(compare_towers(reference, observed).position, Verdict::kChanged);

  observed.pose.yaw_rad = 0.02;  // 死区内
  EXPECT_EQ(compare_towers(reference, observed).position, Verdict::kUnchanged);
}

TEST(TowerChangeDetector, InvalidObservationYieldsAllUnknown) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.valid = false;
  const auto report = compare_towers(reference, observed);
  EXPECT_EQ(report.structure, Verdict::kUnknown);
  EXPECT_EQ(report.position, Verdict::kUnknown);
  EXPECT_EQ(report.top_face, Verdict::kUnknown);
  EXPECT_FALSE(report.all_known);
  // 关键：不能因为"看不见"就报没变
  EXPECT_FALSE(report.any_changed);
  EXPECT_NE(report.detail.find("不可用"), std::string::npos);
}

TEST(TowerChangeDetector, LowConfidenceYieldUnknown) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.confidence = 0.3;  // < confidence_min
  const auto report = compare_towers(reference, observed);
  EXPECT_EQ(report.structure, Verdict::kUnknown);
  EXPECT_FALSE(report.all_known);
}

TEST(TowerChangeDetector, TopFaceChangeIsDetectedSeparately) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.top_face = "MIXED_RED_POS_X";
  const auto report = compare_towers(reference, observed);
  EXPECT_EQ(report.top_face, Verdict::kChanged);
  EXPECT_EQ(report.structure, Verdict::kUnchanged);
  EXPECT_EQ(report.position, Verdict::kUnchanged);
}

TEST(TowerChangeDetector, MissingTopFaceIsUnknownNotUnchanged) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.top_face.clear();
  const auto report = compare_towers(reference, observed);
  EXPECT_EQ(report.top_face, Verdict::kUnknown);
  EXPECT_FALSE(report.all_known);
  EXPECT_FALSE(report.any_changed);
}

TEST(TowerChangeDetector, MissingYawKeepsPositionUnknownWhenShiftSmall) {
  auto reference = make_observation();
  auto observed = make_observation();
  reference.pose.yaw_rad = std::numeric_limits<double>::quiet_NaN();
  observed.pose.yaw_rad = std::numeric_limits<double>::quiet_NaN();
  const auto report = compare_towers(reference, observed);
  // 平移在死区内，但偏航不可知 -> 位置只能 UNKNOWN
  EXPECT_EQ(report.position, Verdict::kUnknown);
  EXPECT_FALSE(report.all_known);
}

TEST(TowerChangeDetector, DetailNamesTheChangedAspect) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.color_order = "BB";
  const auto report = compare_towers(reference, observed);
  EXPECT_NE(report.detail.find("structure=CHANGED"), std::string::npos);
  EXPECT_NE(report.detail.find("position=UNCHANGED"), std::string::npos);
}

TEST(TowerChangeDetector, ThresholdsAreRespected) {
  auto reference = make_observation();
  auto observed = make_observation();
  observed.pose.translation_m = {{1.05, 0.5, 0.6}};  // 50 mm

  ChangeThresholds strict;
  strict.position_m = 0.010;
  EXPECT_EQ(compare_towers(reference, observed, strict).position, Verdict::kChanged);

  ChangeThresholds loose;
  loose.position_m = 0.100;
  EXPECT_EQ(compare_towers(reference, observed, loose).position, Verdict::kUnchanged);
}

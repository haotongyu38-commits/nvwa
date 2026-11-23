#include "nvwa_tracking/tower_registry.hpp"

#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

using nvwa::tracking::AuditFinding;
using nvwa::tracking::TowerIdentity;
using nvwa::tracking::TowerObservation;
using nvwa::tracking::TowerRegistry;

namespace
{
TowerObservation make_observation(double stamp_s, bool valid = true, double confidence = 0.85)
{
  TowerObservation observation;
  observation.valid = valid;
  observation.observed_at_s = stamp_s;
  observation.confidence = confidence;
  observation.source_level = 2;
  observation.n_layers = 2;
  observation.color_order = "RB";
  observation.top_face = "R";
  observation.pose.translation_m = {{1.0, 2.0, 0.6}};
  observation.pose.yaw_rad = 0.3;
  return observation;
}

bool has_code(const std::vector<AuditFinding> & findings, const std::string & code)
{
  for (const auto & finding : findings) {
    if (finding.code == code) {
      return true;
    }
  }
  return false;
}
}  // namespace

TEST(TowerRegistry, NamesForThreeIdentities) {
  TowerRegistry registry;
  ASSERT_TRUE(registry.register_site(3));

  const auto record = registry.find(3);
  ASSERT_TRUE(record.has_value());
  EXPECT_EQ(record->names.site, "tower_site_03");
  EXPECT_EQ(record->names.reference, "tower_03_reference");
  EXPECT_EQ(record->names.observed, "tower_03_observed");

  // 三个名字必须互不相同：混用一个就是本模块存在的理由
  EXPECT_NE(record->names.site, record->names.reference);
  EXPECT_NE(record->names.site, record->names.observed);
  EXPECT_NE(record->names.reference, record->names.observed);
}

TEST(TowerRegistry, ParseFrameNameRecoversIdentity) {
  TowerRegistry registry;
  ASSERT_TRUE(registry.register_site(7));

  const auto site = registry.parse_frame_name("tower_site_07");
  ASSERT_TRUE(site.has_value());
  EXPECT_EQ(site->site_id, 7);
  EXPECT_EQ(site->identity, TowerIdentity::kSite);

  const auto reference = registry.parse_frame_name("tower_07_reference");
  ASSERT_TRUE(reference.has_value());
  EXPECT_EQ(reference->identity, TowerIdentity::kReference);

  const auto observed = registry.parse_frame_name("tower_07_observed");
  ASSERT_TRUE(observed.has_value());
  EXPECT_EQ(observed->identity, TowerIdentity::kObserved);

  // 未登记的名字一律不认：绝不"猜一个站点号"
  EXPECT_FALSE(registry.parse_frame_name("tower_07").has_value());
  EXPECT_FALSE(registry.parse_frame_name("tower_7_observed").has_value());
  EXPECT_FALSE(registry.parse_frame_name("").has_value());
}

TEST(TowerRegistry, RegisterRejectsOutOfRangeAndIsIdempotent) {
  TowerRegistry registry(9);
  EXPECT_FALSE(registry.register_site(0));
  EXPECT_FALSE(registry.register_site(-1));
  EXPECT_FALSE(registry.register_site(10));

  ASSERT_TRUE(registry.register_site(5));
  EXPECT_FALSE(registry.register_site(5));  // 幂等：重复登记不覆盖
  EXPECT_EQ(registry.site_count(), 1);
}

TEST(TowerRegistry, UpdateRejectsUnregisteredSite) {
  TowerRegistry registry;
  EXPECT_FALSE(registry.update_observed(4, make_observation(1.0)));
}

TEST(TowerRegistry, UpdateRejectsTimestampBackflow) {
  TowerRegistry registry;
  ASSERT_TRUE(registry.register_site(1));
  ASSERT_TRUE(registry.update_observed(1, make_observation(10.0)));
  // 倒灌：旧观测不许改写新状态
  EXPECT_FALSE(registry.update_observed(1, make_observation(9.5)));
  EXPECT_DOUBLE_EQ(registry.find(1)->observed.observed_at_s, 10.0);
}

TEST(TowerRegistry, UnknownObservationIsAcceptedButNotValid) {
  TowerRegistry registry;
  ASSERT_TRUE(registry.register_site(1));
  // UNKNOWN 是一等输出：时间戳前进就接受，但 valid 必须是 false
  EXPECT_TRUE(registry.update_observed(1, make_observation(3.0, false, 0.0)));
  EXPECT_FALSE(registry.find(1)->observed.valid);
  EXPECT_FALSE(has_code(registry.audit(), "FROZEN_TIMESTAMP"));
}

TEST(TowerRegistry, RejectsNonFiniteStampAndBadConfidence) {
  TowerRegistry registry;
  ASSERT_TRUE(registry.register_site(1));
  EXPECT_FALSE(registry.update_observed(1, make_observation(std::numeric_limits<double>::quiet_NaN())));
  EXPECT_FALSE(registry.update_observed(1, make_observation(1.0, true, 1.5)));
  EXPECT_FALSE(registry.update_observed(1, make_observation(1.0, true, -0.1)));
}

TEST(TowerRegistry, FrozenTimestampIsReportedNotSilentlyDropped) {
  TowerRegistry registry;
  registry.frozen_streak_threshold = 3;
  ASSERT_TRUE(registry.register_site(2));

  ASSERT_TRUE(registry.update_observed(2, make_observation(5.0)));
  EXPECT_FALSE(has_code(registry.audit(), "FROZEN_TIMESTAMP"));

  // 同一时间戳连续出现：数据仍然收下（藏起来只会让症状更难查），但审计必须报
  ASSERT_TRUE(registry.update_observed(2, make_observation(5.0)));
  ASSERT_TRUE(registry.update_observed(2, make_observation(5.0)));
  ASSERT_TRUE(registry.update_observed(2, make_observation(5.0)));
  EXPECT_TRUE(has_code(registry.audit(), "FROZEN_TIMESTAMP"));

  // 时间戳重新前进后，症状消失
  ASSERT_TRUE(registry.update_observed(2, make_observation(5.2)));
  EXPECT_FALSE(has_code(registry.audit(), "FROZEN_TIMESTAMP"));
}

TEST(TowerRegistry, FreezeRequiresValidObservation) {
  TowerRegistry registry;
  ASSERT_TRUE(registry.register_site(1));
  // 从未观测过 -> 不许冻结（更不许拿零位姿当参考）
  EXPECT_FALSE(registry.freeze_reference(1));

  ASSERT_TRUE(registry.update_observed(1, make_observation(2.0, false, 0.0)));
  EXPECT_FALSE(registry.freeze_reference(1));
}

TEST(TowerRegistry, ReferenceIsStableAfterFreeze) {
  TowerRegistry registry;
  ASSERT_TRUE(registry.register_site(1));
  auto observation = make_observation(2.0);
  observation.pose.translation_m = {{1.0, 1.0, 0.6}};
  ASSERT_TRUE(registry.update_observed(1, observation));
  ASSERT_TRUE(registry.freeze_reference(1));

  const auto frozen = registry.find(1)->reference;
  EXPECT_TRUE(registry.find(1)->has_reference);

  // 后续观测怎么变，参考都不许跟着动
  auto moved = make_observation(3.0);
  moved.pose.translation_m = {{9.0, 9.0, 0.6}};
  ASSERT_TRUE(registry.update_observed(1, moved));
  EXPECT_DOUBLE_EQ(registry.find(1)->reference.pose.translation_m[0], frozen.pose.translation_m[0]);
  EXPECT_DOUBLE_EQ(registry.find(1)->observed.pose.translation_m[0], 9.0);
  EXPECT_FALSE(has_code(registry.audit(), "REFERENCE_REWRITTEN"));
}

TEST(TowerRegistry, ClearReferenceAllowsRefreeze) {
  TowerRegistry registry;
  ASSERT_TRUE(registry.register_site(1));
  ASSERT_TRUE(registry.update_observed(1, make_observation(2.0)));
  ASSERT_TRUE(registry.freeze_reference(1));
  EXPECT_TRUE(registry.clear_reference(1));
  EXPECT_FALSE(registry.find(1)->has_reference);

  ASSERT_TRUE(registry.update_observed(1, make_observation(4.0)));
  EXPECT_TRUE(registry.freeze_reference(1));  // 重建后允许重新冻结
  EXPECT_TRUE(registry.find(1)->has_reference);
}

TEST(TowerRegistry, MultipleSitesDoNotCollide) {
  TowerRegistry registry;
  for (int site = 1; site <= 12; ++site) {
    ASSERT_TRUE(registry.register_site(site));
  }
  ASSERT_TRUE(registry.update_observed(1, make_observation(1.0)));
  ASSERT_TRUE(registry.update_observed(12, make_observation(1.0)));

  const auto first = registry.parse_frame_name("tower_01_observed");
  const auto last = registry.parse_frame_name("tower_12_observed");
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(last.has_value());
  EXPECT_EQ(first->site_id, 1);
  EXPECT_EQ(last->site_id, 12);
  EXPECT_FALSE(has_code(registry.audit(), "NAME_CONFLICT"));
  EXPECT_EQ(registry.snapshot().size(), 12u);
}

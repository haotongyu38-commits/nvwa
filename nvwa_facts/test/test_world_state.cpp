// 世界状态表测试：TTL 降级与"拒绝倒灌"。
//
// 行为树唯一的输入就是这张表，所以它的两个语义必须钉死：
// 1. **过期是常态**：过期记录必须同时把 state 打成 UNKNOWN、confidence 归零、
//    来源等级降到 L3_PRIOR。只改 state 不改等级，消费者会以为"这是刚用 ROI 拟合出来的"，
//    于是拿一条 10 秒前的观测去做精放 —— 这是最典型的"看起来一切正常"的失败。
// 2. **拒绝倒灌**：多路相机、跟踪器补帧、bag 乱序回放都会送来旧时刻的观测。
//    允许覆盖的话，表会在新值与旧值之间来回跳，行为树持续抖动
//    （同一个塔位一会儿有一会儿没有），而日志里两条记录看起来都对。
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "nvwa_facts/world_state.hpp"

using nvwa::facts::SlotGroup;
using nvwa::facts::SlotRecord;
using nvwa::facts::SourceLevel;
using nvwa::facts::TruthValue;
using nvwa::facts::WorldStateTable;

namespace
{
SlotRecord make_record(
  const std::string & group, const std::string & slot_id, const std::string & state,
  double confidence, double stamp_s, double ttl_s, SourceLevel level = SourceLevel::L0_ROI_3D)
{
  SlotRecord record;
  record.group = group;
  record.slot_id = slot_id;
  record.state = state;
  record.confidence = confidence;
  record.stamp_s = stamp_s;
  record.source_level = level;
  record.ttl_s = ttl_s;
  record.detail = "test";
  return record;
}
}  // namespace

TEST(WorldStateTest, UpdateThenGetKeepsFreshRecord)
{
  WorldStateTable table;
  EXPECT_TRUE(table.update(make_record("transfer", "transfer_01", "350_RED", 0.9, 10.0, 5.0)));
  EXPECT_EQ(table.size(), 1U);
  EXPECT_EQ(table.writes(), 1);

  const SlotRecord record = table.get("transfer", "transfer_01", 12.0);
  EXPECT_EQ(record.state, "350_RED");
  EXPECT_DOUBLE_EQ(record.confidence, 0.9);
  EXPECT_DOUBLE_EQ(record.stamp_s, 10.0);
  EXPECT_EQ(record.source_level, SourceLevel::L0_ROI_3D);
  // 三值语义：未过期是 TRUE（而不是"真"这种布尔），过期是 UNKNOWN（而不是 FALSE）。
  EXPECT_EQ(record.freshness(12.0), TruthValue::TRUE);
  EXPECT_FALSE(record.expired(12.0));
  // age_s() 没有 now 参数，恒为 0：真正的年龄必须由调用方传 now。
  EXPECT_DOUBLE_EQ(record.age_s(), 0.0);
}

TEST(WorldStateTest, TtlExpiryDegradesEverythingNotJustState)
{
  WorldStateTable table;
  ASSERT_TRUE(table.update(make_record("transfer", "transfer_01", "350_RED", 0.9, 10.0, 5.0)));

  // now - stamp = 6 s > ttl 5 s -> 过期
  const SlotRecord stale = table.get("transfer", "transfer_01", 16.0);
  EXPECT_EQ(stale.state, "UNKNOWN");
  EXPECT_DOUBLE_EQ(stale.confidence, 0.0);
  // **关键**：来源等级必须一起降。保留 L0 而不改 state 语义，会让消费者把过期事实
  // 当成"刚测出来只是内容未知"，进而去做精放。
  EXPECT_EQ(stale.source_level, SourceLevel::L3_PRIOR);
  // 原始观测时刻保留：赛后要回答"最后一次看到是什么时候"。
  EXPECT_DOUBLE_EQ(stale.stamp_s, 10.0);
  EXPECT_EQ(stale.group, "transfer");
  EXPECT_EQ(stale.slot_id, "transfer_01");
  EXPECT_EQ(stale.freshness(16.0), TruthValue::UNKNOWN);
  EXPECT_NE(stale.detail.find("TTL_EXPIRED"), std::string::npos) << stale.detail;
  // 日志里必须还能看出原先是什么，否则"为什么它突然变空了"永远查不到。
  EXPECT_NE(stale.detail.find("was=350_RED"), std::string::npos) << stale.detail;
  EXPECT_NE(stale.detail.find("age=6.00s"), std::string::npos) << stale.detail;

  // 边界：now - stamp == ttl 时**仍然有效**（<= 语义）。
  EXPECT_EQ(table.get("transfer", "transfer_01", 15.0).freshness(15.0), TruthValue::TRUE);
}

TEST(WorldStateTest, RejectsStaleOverwrite)
{
  WorldStateTable table;
  ASSERT_TRUE(table.update(make_record("tower", "l1_public_1", "STACK_READY", 0.8, 10.0, 10.0)));

  // 更旧的观测必须被拒绝（返回值 false，调用方可打 warning）。
  EXPECT_FALSE(table.update(make_record("tower", "l1_public_1", "COMPLETE", 0.9, 9.0, 10.0)));
  EXPECT_EQ(table.writes(), 1);
  // 表里仍然是那条新记录：若允许覆盖，行为树会看到状态在 9 s 与 10 s 之间反复跳。
  EXPECT_EQ(table.get("tower", "l1_public_1", 10.5).state, "STACK_READY");

  // 同一时刻的重复观测允许覆盖（幂等重放，例如同一帧被两路订阅各写一次）。
  EXPECT_TRUE(table.update(make_record("tower", "l1_public_1", "COMPLETE", 0.95, 10.0, 10.0)));
  EXPECT_EQ(table.writes(), 2);
  EXPECT_EQ(table.get("tower", "l1_public_1", 10.5).state, "COMPLETE");

  // 更新的观测正常覆盖。
  EXPECT_TRUE(table.update(make_record("tower", "l1_public_1", "LEANING", 0.9, 11.0, 10.0)));
  EXPECT_EQ(table.get("tower", "l1_public_1", 11.5).state, "LEANING");
}

TEST(WorldStateTest, UpdateManyCountsOnlyAcceptedWrites)
{
  WorldStateTable table;
  ASSERT_TRUE(table.update(make_record("transfer", "transfer_01", "350_RED", 0.9, 10.0, 5.0)));
  const std::vector<SlotRecord> batch{
    make_record("transfer", "transfer_01", "EMPTY", 0.9, 9.5, 5.0),           // 倒灌，拒绝
    make_record("transfer", "transfer_02", "350_BLUE", 0.9, 10.0, 5.0),       // 新写入
    make_record("pedestal", "central_base", "PRESENT", 0.7, 10.0, 10.0),      // 新写入
  };
  EXPECT_EQ(table.update_many(batch), 2);
  EXPECT_EQ(table.size(), 3U);
}

TEST(WorldStateTest, UnregisteredSlotReturnsUnknownInsteadOfThrowing)
{
  WorldStateTable table;
  // "没观测到"是正常事实：返回一条 UNKNOWN 记录，而不是逼调用方写 try
  // （那类 try 通常写成"忽略"，反而更容易掩盖问题）。
  const SlotRecord record = table.get("transfer", "transfer_09", 42.0);
  EXPECT_EQ(record.state, "UNKNOWN");
  EXPECT_DOUBLE_EQ(record.confidence, 0.0);
  EXPECT_EQ(record.source_level, SourceLevel::L3_PRIOR);
  EXPECT_DOUBLE_EQ(record.ttl_s, 0.0);
  EXPECT_EQ(record.detail, "UNREGISTERED");
  EXPECT_DOUBLE_EQ(record.stamp_s, 42.0);
}

TEST(WorldStateTest, RegisteredSlotsAreHonestlyUnobserved)
{
  WorldStateTable table;
  table.register_slots("transfer", {"transfer_01", "transfer_02"}, 5.0);
  EXPECT_EQ(table.size(), 2U);
  // 预注册不是观测：stamp 必须是 0（"从未观测"），不能写 now 假装刚看到。
  const SlotRecord record = table.get("transfer", "transfer_01", 1.0);  // 仍在 ttl=5 s 内
  EXPECT_EQ(record.state, "UNKNOWN");
  EXPECT_DOUBLE_EQ(record.stamp_s, 0.0);
  EXPECT_EQ(record.detail, "UNOBSERVED");
  // 因此任何 now>ttl 的时刻它都是过期的 UNKNOWN（detail 被改写成 TTL_EXPIRED，
  // 这是刻意的：查询时刻的语义是"这条记录现在还能不能用"，而不是"它当初怎么来的"）。
  const SlotRecord stale = table.get("transfer", "transfer_01", 100.0);
  EXPECT_TRUE(stale.expired(100.0));
  EXPECT_EQ(stale.state, "UNKNOWN");
  EXPECT_DOUBLE_EQ(stale.stamp_s, 0.0);
  EXPECT_NE(stale.detail.find("TTL_EXPIRED"), std::string::npos) << stale.detail;

  // SlotGroup 重载与字符串重载等价。
  table.register_slots(SlotGroup::PEDESTAL, {"central_base"}, 10.0);
  EXPECT_EQ(table.size(), 3U);
  EXPECT_EQ(table.get(SlotGroup::PEDESTAL, "central_base", 1.0).state, "UNKNOWN");
}

TEST(WorldStateTest, SnapshotIsStableAndFilterable)
{
  WorldStateTable table;
  ASSERT_TRUE(table.update(make_record("transfer", "transfer_02", "350_BLUE", 0.9, 10.0, 5.0)));
  ASSERT_TRUE(table.update(make_record("transfer", "transfer_01", "350_RED", 0.9, 10.0, 5.0)));
  ASSERT_TRUE(table.update(make_record("tower", "l2_center_1", "COMPLETE", 0.8, 10.0, 10.0)));

  const std::vector<SlotRecord> all = table.snapshot(10.0);
  ASSERT_EQ(all.size(), 3U);
  // 按 (group, slot_id) 排序，保证输出稳定可 diff（否则每帧的日志顺序都不一样）。
  EXPECT_EQ(all[0].slot_id, "l2_center_1");  // "tower" < "transfer"
  EXPECT_EQ(all[1].slot_id, "transfer_01");
  EXPECT_EQ(all[2].slot_id, "transfer_02");

  const std::vector<SlotRecord> transfer_only =
    table.snapshot(10.0, std::optional<std::string>("transfer"));
  ASSERT_EQ(transfer_only.size(), 2U);
  EXPECT_EQ(transfer_only[0].group, "transfer");

  const std::vector<SlotRecord> tower_only = table.snapshot(10.0, SlotGroup::TOWER);
  ASSERT_EQ(tower_only.size(), 1U);
  EXPECT_EQ(tower_only[0].slot_id, "l2_center_1");

  // 快照同样应用 TTL：过期内容在快照里也必须是 UNKNOWN。
  const std::vector<SlotRecord> later = table.snapshot(30.0, SlotGroup::TRANSFER);
  ASSERT_EQ(later.size(), 2U);
  EXPECT_EQ(later[0].state, "UNKNOWN");
  EXPECT_EQ(later[0].source_level, SourceLevel::L3_PRIOR);
}

TEST(WorldStateTest, StatesMapIsSlotIdToState)
{
  WorldStateTable table;
  ASSERT_TRUE(table.update(make_record("transfer", "transfer_01", "350_RED", 0.9, 10.0, 5.0)));
  ASSERT_TRUE(table.update(make_record("transfer", "transfer_02", "EMPTY", 0.9, 10.0, 5.0)));
  const std::map<std::string, std::string> states = table.states(SlotGroup::TRANSFER, 10.0);
  ASSERT_EQ(states.size(), 2U);
  EXPECT_EQ(states.at("transfer_01"), "350_RED");
  EXPECT_EQ(states.at("transfer_02"), "EMPTY");
}

TEST(WorldStateTest, PruneDropsOnlyLongUnobservedRecords)
{
  WorldStateTable table;
  table.register_slots("transfer", {"transfer_01", "transfer_02"}, 5.0);
  // transfer_01 有过观测（stamp=10），transfer_02 从未观测（stamp=0）。
  ASSERT_TRUE(table.update(make_record("transfer", "transfer_01", "350_RED", 0.9, 10.0, 5.0)));
  ASSERT_TRUE(table.update(make_record("tower", "l1_public_1", "EMPTY", 0.9, 100.0, 10.0)));

  // now=100：transfer_01 已 90 s 未更新 -> 删除；预注册的 transfer_02 与 tower 保留。
  EXPECT_EQ(table.prune(100.0, 60.0), 1);
  EXPECT_EQ(table.size(), 2U);
  // 删掉之后回到"未注册"，这是可解释的（而不是悄悄变成别的状态）。
  EXPECT_EQ(table.get("transfer", "transfer_01", 100.0).detail, "UNREGISTERED");
  // 预注册槽位不会被删：否则可穷举性被破坏，行为树会问到一个"表里没有"的槽。
  // 判据用 stamp_s==0（"从未观测"）而不是 detail —— 过期视图会把 detail 改写成 TTL_EXPIRED。
  const SlotRecord kept = table.get("transfer", "transfer_02", 100.0);
  EXPECT_DOUBLE_EQ(kept.stamp_s, 0.0);
  EXPECT_EQ(kept.state, "UNKNOWN");
  EXPECT_NE(kept.detail.find("TTL_EXPIRED"), std::string::npos) << kept.detail;
  // 时间窗内的观测不会被删。
  EXPECT_EQ(table.prune(120.0, 60.0), 0);
}

TEST(WorldStateTest, RecordsAccessorSeesEverything)
{
  WorldStateTable table;
  ASSERT_TRUE(table.update(make_record("transfer", "transfer_01", "350_RED", 0.9, 10.0, 5.0)));
  ASSERT_TRUE(table.update(make_record("pedestal", "central_base", "PRESENT", 0.7, 10.0, 10.0)));
  const std::vector<SlotRecord> records = table.records();
  ASSERT_EQ(records.size(), 2U);
  EXPECT_EQ(records[0].group, "pedestal");
  EXPECT_EQ(records[1].group, "transfer");
  // records() 返回副本：调用方一边遍历一边 update 也不会让迭代器失效。
  ASSERT_TRUE(table.update(make_record("transfer", "transfer_02", "EMPTY", 0.9, 11.0, 5.0)));
  EXPECT_EQ(records.size(), 2U);
  EXPECT_EQ(table.size(), 3U);
}

TEST(WorldStateTest, JsonSerialisationKeepsUnitsAndReasons)
{
  const SlotRecord record = make_record("tower", "l1_public_1", "COMPLETE", 0.87654, 12.5, 10.0);
  const std::string json = record.to_json();
  // JSON 里的时间仍是秒、长度仍是米（不在这里转毫米/角度）。
  EXPECT_NE(json.find("\"state\": \"COMPLETE\""), std::string::npos) << json;
  EXPECT_NE(json.find("\"source_level\": \"L0_ROI_3D\""), std::string::npos) << json;
  EXPECT_NE(json.find("\"confidence\": 0.8765"), std::string::npos) << json;
  EXPECT_NE(json.find("\"stamp_s\": 12.5"), std::string::npos) << json;
}

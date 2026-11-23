// 世界状态表：视觉的真正产品。
//
// 为什么"表"比"坐标列表"更重要
// ----------------------------
// 行为树需要的是"**这个槽位现在是什么**"，而不是"我又看到了一堆点"。表带来的三个好处：
//
// 1. **可穷举**：槽位在启动时全部预注册为 UNKNOWN，因此永远不会出现"表里没有这个槽"的
//    歧义。行为树问任何槽位都能拿到有语义的回答。
// 2. **会过期**：每条记录带 TTL，过期自动退化为 UNKNOWN。机器人在动、TR 在送货，昨天的
//    "这里有一件红砖"不能成为今天的行动依据。**过期是常态，不是异常。**
// 3. **可审计**：state/conf/stamp/source_level/ttl/detail 六元组让赛后能回答
//    "当时为什么这么判"。
//
// TTL 过期的处理
// --------------
// 过期时同时把 source_level 降到 L3_PRIOR、confidence 置 0，并保留**原始观测时间戳**。
// 只把 state 改成 UNKNOWN 而保留 L0 等级，会让消费者误以为仍可用（见 SlotRecord::at）。
//
// 注：SlotRecord 定义在 types.hpp —— 它是感知快照的组成部分，放在 types 层可以避免
// types <-> world_state 的循环依赖。包含本头文件即可同时使用 SlotRecord 与 WorldStateTable。
#pragma once

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "meic_vision_common/types.hpp"

namespace meic_vision_common
{
class WorldStateTable
{
public:
  bool update(const SlotRecord & record);

  int update_many(const std::vector<SlotRecord> & records);

  SlotRecord get(const std::string & group, const std::string & slot_id, double now_s) const;
  SlotRecord get(SlotGroup group, const std::string & slot_id, double now_s) const;

  std::vector<SlotRecord> snapshot(
    double now_s, const std::optional<std::string> & group = std::nullopt) const;
  std::vector<SlotRecord> snapshot(double now_s, SlotGroup group) const;

  std::map<std::string, std::string> states(const std::string & group, double now_s) const;
  std::map<std::string, std::string> states(SlotGroup group, double now_s) const;

  void register_slots(
    const std::string & group, const std::vector<std::string> & slot_ids, double ttl_s);
  void register_slots(SlotGroup group, const std::vector<std::string> & slot_ids, double ttl_s);

  std::size_t size() const;
  long long writes() const;

  std::vector<SlotRecord> records() const;

  int prune(double now_s, double keep_unknown_s = 60.0);

private:
  std::map<std::pair<std::string, std::string>, SlotRecord> records_;
  long long writes_ = 0;
};
}  // namespace meic_vision_common

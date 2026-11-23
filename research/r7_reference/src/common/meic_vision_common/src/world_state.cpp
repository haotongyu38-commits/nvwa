#include "meic_vision_common/world_state.hpp"

#include <algorithm>

namespace meic_vision_common
{
bool WorldStateTable::update(const SlotRecord & record)
{
  const std::pair<std::string, std::string> key{record.group, record.slot_id};
  const auto existing = records_.find(key);
  if (existing != records_.end() && record.stamp_s < existing->second.stamp_s) {
    // 倒灌：这条观测比表里已有的更旧。拒绝写入但**不报错**（多路相机同时跑时这是常态），
    // 只由调用方按返回值决定是否打 warning。
    return false;
  }
  records_[key] = record;
  ++writes_;
  return true;
}

int WorldStateTable::update_many(const std::vector<SlotRecord> & records)
{
  int written = 0;
  for (const SlotRecord & record : records) {
    if (update(record)) {
      ++written;
    }
  }
  return written;
}

SlotRecord WorldStateTable::get(
  const std::string & group, const std::string & slot_id, double now_s) const
{
  const auto iterator = records_.find({group, slot_id});
  if (iterator == records_.end()) {
    SlotRecord unknown;
    unknown.group = group;
    unknown.slot_id = slot_id;
    unknown.state = "UNKNOWN";
    unknown.confidence = 0.0;
    // 未注册的槽位用 now 当 stamp：它表达的是"我在此刻问了，答案是不知道"，
    // 与"从未观测"（stamp_s=0）区分开，且不会因为 now-0 > ttl 而被判成"过期"。
    unknown.stamp_s = now_s;
    unknown.source_level = SourceLevel::L3_PRIOR;
    unknown.ttl_s = 0.0;
    unknown.detail = "UNREGISTERED";
    return unknown;
  }
  return iterator->second.at(now_s);
}

SlotRecord WorldStateTable::get(SlotGroup group, const std::string & slot_id, double now_s) const
{
  return get(to_string(group), slot_id, now_s);
}

std::vector<SlotRecord> WorldStateTable::snapshot(
  double now_s, const std::optional<std::string> & group) const
{
  std::vector<SlotRecord> rows;
  rows.reserve(records_.size());
  for (const auto & entry : records_) {
    if (group.has_value() && entry.second.group != *group) {
      continue;
    }
    rows.push_back(entry.second.at(now_s));
  }
  // map 已经按 (group, slot_id) 排好序，但 at() 不会改变 group/slot_id，
  // 所以顺序天然稳定；这里不再二次排序，避免"两份排序键不一致"的隐患。
  return rows;
}

std::vector<SlotRecord> WorldStateTable::snapshot(double now_s, SlotGroup group) const
{
  return snapshot(now_s, std::optional<std::string>(to_string(group)));
}

std::map<std::string, std::string> WorldStateTable::states(
  const std::string & group, double now_s) const
{
  std::map<std::string, std::string> result;
  for (const SlotRecord & record : snapshot(now_s, std::optional<std::string>(group))) {
    result[record.slot_id] = record.state;
  }
  return result;
}

std::map<std::string, std::string> WorldStateTable::states(SlotGroup group, double now_s) const
{
  return states(to_string(group), now_s);
}

void WorldStateTable::register_slots(
  const std::string & group, const std::vector<std::string> & slot_ids, double ttl_s)
{
  for (const std::string & slot_id : slot_ids) {
    SlotRecord record;
    record.group = group;
    record.slot_id = slot_id;
    record.state = "UNKNOWN";
    record.confidence = 0.0;
    record.stamp_s = 0.0;  // 从未观测
    record.source_level = SourceLevel::L3_PRIOR;
    record.ttl_s = ttl_s;
    record.detail = "UNOBSERVED";
    // 预注册直接写表，**不走 update**：update 的倒灌检查是为了保护"更旧的观测"，
    // 而预注册本来就是"比任何观测都旧"的占位，让它走 update 会被一条更旧的记录挡住。
    records_[{group, slot_id}] = record;
  }
}

void WorldStateTable::register_slots(
  SlotGroup group, const std::vector<std::string> & slot_ids, double ttl_s)
{
  register_slots(to_string(group), slot_ids, ttl_s);
}

std::size_t WorldStateTable::size() const
{
  return records_.size();
}

long long WorldStateTable::writes() const
{
  return writes_;
}

std::vector<SlotRecord> WorldStateTable::records() const
{
  std::vector<SlotRecord> result;
  result.reserve(records_.size());
  for (const auto & entry : records_) {
    result.push_back(entry.second);
  }
  return result;
}

int WorldStateTable::prune(double now_s, double keep_unknown_s)
{
  int removed = 0;
  for (auto iterator = records_.begin(); iterator != records_.end();) {
    const SlotRecord & record = iterator->second;
    if (record.stamp_s > 0.0 && now_s - record.stamp_s > keep_unknown_s) {
      iterator = records_.erase(iterator);
      ++removed;
    } else {
      ++iterator;
    }
  }
  return removed;
}
}  // namespace meic_vision_common

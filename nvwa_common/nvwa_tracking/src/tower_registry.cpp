#include "nvwa_tracking/tower_registry.hpp"

#include <cmath>
#include <cstdio>
#include <set>

namespace nvwa::tracking
{
  namespace
  {
    bool finite(double value)
    {
      return std::isfinite(value);
    }
  } // namespace

  const char *to_string(TowerIdentity identity)
  {
    switch (identity)
    {
    case TowerIdentity::kSite:
      return "SITE";
    case TowerIdentity::kReference:
      return "REFERENCE";
    case TowerIdentity::kObserved:
      return "OBSERVED";
    }
    return "UNKNOWN";
  }

  TowerRegistry::TowerRegistry(int max_site_id)
      : max_site_id_(max_site_id) {}

  FrameNameSet TowerRegistry::make_names(int site_id)
  {
    FrameNameSet names;
    names.site_id = site_id;
    // 命名格式写死在这里：tower_site_01 / tower_01_reference / tower_01_observed。
    // 宽度固定 2 —— 宽度不固定会让 frame 名随站点号跳变，现场最容易看错。
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "tower_site_%02d", site_id);
    names.site = buffer;
    std::snprintf(buffer, sizeof(buffer), "tower_%02d_reference", site_id);
    names.reference = buffer;
    std::snprintf(buffer, sizeof(buffer), "tower_%02d_observed", site_id);
    names.observed = buffer;
    return names;
  }

  bool TowerRegistry::register_site(int site_id)
  {
    if (site_id < 1 || site_id > max_site_id_)
    {
      return false;
    }
    if (records_.count(site_id) != 0)
    {
      return false; // 幂等：重复登记不改名字、不清数据
    }
    TowerRecord record;
    record.names = make_names(site_id);
    records_[site_id] = record;

    name_index_[record.names.site] = FrameNameInfo{site_id, TowerIdentity::kSite};
    name_index_[record.names.reference] = FrameNameInfo{site_id, TowerIdentity::kReference};
    name_index_[record.names.observed] = FrameNameInfo{site_id, TowerIdentity::kObserved};
    return true;
  }

  bool TowerRegistry::is_registered(int site_id) const
  {
    return records_.count(site_id) != 0;
  }

  std::optional<TowerRecord> TowerRegistry::find(int site_id) const
  {
    const auto entry = records_.find(site_id);
    if (entry == records_.end())
    {
      return std::nullopt;
    }
    return entry->second;
  }

  std::vector<TowerRecord> TowerRegistry::snapshot() const
  {
    std::vector<TowerRecord> records;
    records.reserve(records_.size());
    for (const auto &entry : records_)
    {
      records.push_back(entry.second);
    }
    return records;
  }

  std::optional<FrameNameInfo> TowerRegistry::parse_frame_name(const std::string &frame_name) const
  {
    const auto entry = name_index_.find(frame_name);
    if (entry == name_index_.end())
    {
      return std::nullopt;
    }
    return entry->second;
  }

  bool TowerRegistry::update_observed(int site_id, const TowerObservation &observation)
  {
    auto entry = records_.find(site_id);
    if (entry == records_.end())
    {
      return false;
    }
    if (!finite(observation.observed_at_s))
    {
      return false;
    }
    if (observation.valid && (observation.confidence < 0.0 || observation.confidence > 1.0))
    {
      return false;
    }

    const auto last = last_stamp_s_.find(site_id);
    if (last != last_stamp_s_.end() && observation.observed_at_s < last->second)
    {
      return false; // 时间戳倒灌：宁可不更新，也不让世界状态表被"旧观测"改写
    }

    if (last != last_stamp_s_.end() && observation.observed_at_s == last->second)
    {
      // 相同时间戳不拒绝（拒绝会让"冻结"这个症状被藏起来），但要计数并在 audit 里报。
      same_stamp_streak_[site_id] += 1;
    }
    else
    {
      same_stamp_streak_[site_id] = 0;
    }
    last_stamp_s_[site_id] = observation.observed_at_s;
    entry->second.observed = observation;
    return true;
  }

  bool TowerRegistry::freeze_reference(int site_id)
  {
    auto entry = records_.find(site_id);
    if (entry == records_.end())
    {
      return false;
    }
    if (!entry->second.observed.valid)
    {
      return false; // 当前观测是 UNKNOWN：没有东西可冻结，不许拿上一次的旧值凑
    }
    entry->second.reference = entry->second.observed;
    entry->second.has_reference = true;
    entry->second.reference_frozen_at_s = entry->second.observed.observed_at_s;
    reference_signature_[site_id] = entry->second.observed.observed_at_s;
    return true;
  }

  bool TowerRegistry::clear_reference(int site_id)
  {
    auto entry = records_.find(site_id);
    if (entry == records_.end())
    {
      return false;
    }
    entry->second.reference = TowerObservation{};
    entry->second.has_reference = false;
    entry->second.reference_frozen_at_s = std::numeric_limits<double>::quiet_NaN();
    reference_signature_.erase(site_id);
    return true;
  }

  std::vector<AuditFinding> TowerRegistry::audit() const
  {
    std::vector<AuditFinding> findings;

    for (const auto &entry : records_)
    {
      const int site_id = entry.first;
      const TowerRecord &record = entry.second;

      const auto streak = same_stamp_streak_.find(site_id);
      if (streak != same_stamp_streak_.end() && streak->second >= frozen_streak_threshold)
      {
        findings.push_back(
            {"FROZEN_TIMESTAMP", site_id,
             "连续 " + std::to_string(streak->second) + " 次观测时间戳相同（观测时刻没有前进）"});
      }

      if (record.has_reference)
      {
        const auto signature = reference_signature_.find(site_id);
        const bool rewritten = signature == reference_signature_.end() ||
                               !finite(record.reference_frozen_at_s) ||
                               std::fabs(signature->second - record.reference_frozen_at_s) > 1e-9;
        if (rewritten)
        {
          findings.push_back(
              {"REFERENCE_REWRITTEN", site_id, "完成态参考被改写（只允许 freeze/clear 改变它）"});
        }
        if (!record.reference.valid)
        {
          findings.push_back(
              {"REFERENCE_INVALID", site_id, "参考快照本身不是有效观测（不该被冻结）"});
        }
      }

      if (record.observed.valid && !finite(record.observed.pose.yaw_rad))
      {
        // yaw 缺失但 valid=true：方位角是塔顶朝向判定的前提，必须显式报出来。
        findings.push_back({"YAW_MISSING", site_id, "观测有效但 yaw 不是有限值"});
      }
    }

    // 名字冲突：三套名字必须互不相同，且被不同站点占用的情况不该出现。
    std::set<std::string> seen;
    for (const auto &entry : name_index_)
    {
      if (!seen.insert(entry.first).second)
      {
        findings.push_back({"NAME_CONFLICT", entry.second.site_id, "坐标系名重复：" + entry.first});
      }
    }
    return findings;
  }
} // namespace nvwa::tracking

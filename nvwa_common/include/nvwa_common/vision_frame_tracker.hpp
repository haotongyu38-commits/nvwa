#pragma once
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>

namespace nvwa {
using VisionFrameKey = std::pair<std::string, int64_t>;

struct VisionFrameProgress {
  bool expected_known=false;
  bool complete=false;
  bool overflow=false;
  uint32_t expected=0;
  uint32_t processed=0;
  uint32_t valid=0;
  uint32_t rejected=0;
};

struct VisionFrameUpdate {
  bool accepted=true;
  bool duplicate=false;
  bool mismatch=false;
  VisionFrameProgress progress;
};

// Correlates one detector result per NMS detection with its frame-complete
// heartbeat. It is acquisition-keyed, bounded and independent of ROS types.
class VisionFrameTracker {
  struct Entry {
    VisionFrameProgress progress;
    std::set<uint32_t> indices;
  };
public:
  explicit VisionFrameTracker(std::size_t capacity=64):capacity_(capacity) {
    if(capacity_==0)capacity_=1;
  }

  VisionFrameUpdate begin(const VisionFrameKey& key,uint32_t expected) {
    VisionFrameUpdate out;
    if(key.first.empty()||key.second<=0||expected>256){out.accepted=false;return out;}
    auto& entry=entries_[key];
    auto& p=entry.progress;
    if(p.expected_known&&p.expected!=expected){
      out.accepted=false;out.mismatch=true;out.progress=p;return out;
    }
    p.expected_known=true;p.expected=expected;
    refresh(p);
    out.progress=p;trim();return out;
  }

  VisionFrameUpdate record(const VisionFrameKey& key,uint32_t index,bool valid) {
    VisionFrameUpdate out;
    if(key.first.empty()||key.second<=0){out.accepted=false;return out;}
    auto& entry=entries_[key];
    auto& p=entry.progress;
    if(entry.indices.count(index)){
      out.accepted=false;out.duplicate=true;out.progress=p;return out;
    }
    if(p.expected_known&&(index>=p.expected||p.processed>=p.expected)){
      p.overflow=true;out.accepted=false;out.progress=p;return out;
    }
    entry.indices.insert(index);++p.processed;
    if(valid)++p.valid;else ++p.rejected;
    refresh(p);out.progress=p;trim();return out;
  }

  bool contains(const VisionFrameKey& key,uint32_t index)const {
    auto it=entries_.find(key);
    return it!=entries_.end()&&it->second.indices.count(index)!=0;
  }
  std::optional<VisionFrameProgress> get(const VisionFrameKey& key)const {
    auto it=entries_.find(key);
    if(it==entries_.end())return std::nullopt;
    return it->second.progress;
  }
  void erase(const VisionFrameKey& key){entries_.erase(key);}
  void eraseFrame(const std::string& frame){
    for(auto it=entries_.begin();it!=entries_.end();)
      if(it->first.first==frame)it=entries_.erase(it);else ++it;
  }
  std::size_t size()const{return entries_.size();}
private:
  static void refresh(VisionFrameProgress& p) {
    p.overflow=p.expected_known&&p.processed>p.expected;
    p.complete=p.expected_known&&p.processed==p.expected;
  }
  void trim() {
    while(entries_.size()>capacity_)entries_.erase(entries_.begin());
  }
  std::size_t capacity_;
  std::map<VisionFrameKey,Entry> entries_;
};
}

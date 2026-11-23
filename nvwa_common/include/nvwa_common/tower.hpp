#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>
namespace nvwa {
struct TowerObservation {
  int id=0;
  double stamp=0;
  std::vector<std::string> layers;
  std::string top_orientation="UNKNOWN";
  double confidence=0;
  std::optional<std::array<double,3>> pose_xyyaw;
};
struct TowerChange {
  int tower_id=0;
  std::string kind;
  uint64_t version=0;
  double stamp=0;
};
class TowerRegistry {
 public:
  explicit TowerRegistry(int confirmations=3,double min_confidence=0.8,
                         double moved_m=0.05)
    : confirmations_(confirmations),min_confidence_(min_confidence),moved_m_(moved_m) {
    if(confirmations_<1)throw std::invalid_argument("confirmations");
  }
  void completeVerified(const TowerObservation& observation) {
    if(observation.id<1 || observation.id>8)throw std::invalid_argument("site id");
    Record& r=records_[observation.id];
    r.reference=observation;r.last=observation;
    r.version++;r.pending.clear();r.count=0;r.latched.clear();
  }
  std::optional<TowerChange> observe(const TowerObservation& o) {
    auto it=records_.find(o.id);
    if(it==records_.end() || o.confidence<min_confidence_ ||
       !std::isfinite(o.stamp) || !std::isfinite(o.confidence) || o.confidence>1)
      return std::nullopt;
    auto& r=it->second;
    if(o.stamp<=r.last.stamp)return std::nullopt;
    r.last=o;
    std::string kind;
    if(o.layers!=r.reference.layers) kind="STRUCTURE_CHANGED";
    else if(o.top_orientation!="UNKNOWN" && r.reference.top_orientation!="UNKNOWN" &&
            o.top_orientation!=r.reference.top_orientation)kind="TOP_FLIPPED";
    else if(o.pose_xyyaw && r.reference.pose_xyyaw){
      auto a=*o.pose_xyyaw,b=*r.reference.pose_xyyaw;
      if(std::hypot(a[0]-b[0],a[1]-b[1])>moved_m_)kind="TOWER_MOVED";
    }
    if(kind.empty()){r.pending.clear();r.count=0;r.latched.clear();return std::nullopt;}
    if(r.latched==kind)return std::nullopt;
    if(r.pending!=kind){r.pending=kind;r.count=0;}
    if(++r.count<confirmations_)return std::nullopt;
    r.count=0;r.pending.clear();r.latched=kind;
    return TowerChange{o.id,kind,++r.version,o.stamp};
  }
 private:
  struct Record {
    TowerObservation reference,last;
    uint64_t version=0;
    std::string pending,latched;
    int count=0;
  };
  std::unordered_map<int,Record> records_;
  int confirmations_;double min_confidence_,moved_m_;
};
} // namespace nvwa

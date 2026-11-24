#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
namespace nvwa::tracking {
struct TowerEventObservation {
  int id=0;
  double stamp=0;
  std::vector<std::string> layers;
  std::string top_orientation="UNKNOWN";
  double confidence=0;
  std::optional<std::array<double,3>> pose_xyyaw;
};
struct TowerChangeEvent {
  int tower_id=0;
  std::string kind;
  uint64_t version=0;
  double stamp=0;
};
class TowerEventRegistry {
public:
  explicit TowerEventRegistry(int confirmations=3,double min_confidence=0.8,
                         double moved_m=0.05)
    : confirmations_(confirmations),min_confidence_(min_confidence),moved_m_(moved_m) {
    if(confirmations_<1 || min_confidence_<0 || min_confidence_>1)
      throw std::invalid_argument("tower parameters");
  }
  // Store immutable expected reference only after external operation verification.
  void completeVerified(const TowerEventObservation& obs) {
    if(obs.id<1||obs.id>8)throw std::invalid_argument("site id");
    auto& r=records_[obs.id];
    r.reference=obs;
    r.confirmed=obs;
    r.last=obs;
    ++r.version;
    r.pending.clear();
    r.count=0;
  }
  std::optional<TowerChangeEvent> observe(const TowerEventObservation& obs) {
    auto it=records_.find(obs.id);
    if(it==records_.end()||!std::isfinite(obs.stamp)||
       !std::isfinite(obs.confidence)||obs.confidence<min_confidence_||
       obs.confidence>1.0)return std::nullopt;
    auto& r=it->second;
    if(obs.stamp<=r.last.stamp)return std::nullopt;
    r.last=obs;
    std::string change=difference(r.confirmed,obs);
    if(change.empty()) {
      r.pending.clear();r.count=0;
      return std::nullopt;
    }
    // Unknown orientation does not prove an orientation change.
    if(r.pending!=change){r.pending=change;r.count=0;}
    if(++r.count<confirmations_)return std::nullopt;
    r.pending.clear();r.count=0;
    r.confirmed=obs;
    const std::string from_expected=difference(r.reference,obs);
    const bool complete_semantics=
        (r.reference.top_orientation=="UNKNOWN" ||
         obs.top_orientation!="UNKNOWN");
    if(from_expected.empty()&&complete_semantics)change="TOWER_RECOVERED";
    return TowerChangeEvent{obs.id,change,++r.version,obs.stamp};
  }
private:
  std::string difference(const TowerEventObservation& a,
                         const TowerEventObservation& b) const {
    if(a.layers!=b.layers)return "STRUCTURE_CHANGED";
    if(a.top_orientation!="UNKNOWN" && b.top_orientation!="UNKNOWN" &&
       a.top_orientation!=b.top_orientation)return "TOP_FLIPPED";
    if(a.pose_xyyaw && b.pose_xyyaw) {
      const auto& p=*a.pose_xyyaw;const auto& q=*b.pose_xyyaw;
      if(std::hypot(p[0]-q[0],p[1]-q[1])>moved_m_)return "TOWER_MOVED";
    }
    return "";
  }
  struct Record {
    TowerEventObservation reference,confirmed,last;
    uint64_t version=0;
    std::string pending;
    int count=0;
  };
  std::unordered_map<int,Record> records_;
  int confirmations_;
  double min_confidence_,moved_m_;
};
} // namespace nvwa::tracking::tracking

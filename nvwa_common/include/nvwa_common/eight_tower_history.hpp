#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
namespace nvwa {
struct TowerFact {
  int tower_id=0,site_id=0;
  uint64_t version=0;
  double stamp_s=0,confidence=0;
  std::string top="UNKNOWN";
  std::vector<std::string> layers;
  bool verified=false;
};
class EightTowerHistory {
public:
  bool setReference(const TowerFact& f) {
    if(!valid(f)||f.version==0||f.top=="MIXED")return false;
    auto& x=slots_[size_t(f.tower_id-1)];
    if(x.reference && f.version<=x.reference->version)return false;
    x.reference=f;x.unresolved=false;x.last_change_version=0;++revision_;
    return true;
  }
  bool observe(const TowerFact& f) {
    if(!valid(f))return false;
    auto& x=slots_[size_t(f.tower_id-1)];
    if(x.observed && f.stamp_s<=x.observed->stamp_s)return false;
    x.observed=f;++revision_;return true;
  }
  void event(int tower_id) {
    if(tower_id<1||tower_id>8)return;
    auto& x=slots_[size_t(tower_id-1)];
    if(x.reference && !x.unresolved){x.unresolved=true;++revision_;}
  }
  bool change(int tower_id,uint64_t reference_version,uint64_t event_version,bool recovered){
    if(!goodId(tower_id)||!reference_version||!event_version)return false;
    auto& x=slots_[size_t(tower_id-1)];
    if(!x.reference||x.reference->version!=reference_version||event_version<=x.last_change_version)return false;
    x.last_change_version=event_version;x.unresolved=!recovered;++revision_;return true;
  }
  bool referenceExists(int tower_id) const {
    return goodId(tower_id)&&slots_[size_t(tower_id-1)].reference.has_value();
  }
  bool observedFresh(int tower_id,double now_s,double ttl_s=1.5) const {
    if(!goodId(tower_id)||!std::isfinite(now_s)||!std::isfinite(ttl_s)||ttl_s<=0)
      return false;
    const auto& obs=slots_[size_t(tower_id-1)].observed;
    return obs && now_s>=obs->stamp_s && now_s-obs->stamp_s<=ttl_s;
  }
  bool unresolved(int tower_id) const {
    return goodId(tower_id)&&slots_[size_t(tower_id-1)].unresolved;
  }
  uint64_t changeEventVersion(int tower_id)const {
    return goodId(tower_id)?slots_[size_t(tower_id-1)].last_change_version:0;
  }
  uint64_t revision()const {return revision_;}
private:
  struct Slot {std::optional<TowerFact> reference,observed;bool unresolved=false;uint64_t last_change_version=0;};
  static bool goodId(int x){return x>=1&&x<=8;}
  static bool valid(const TowerFact& f) {
    return goodId(f.tower_id)&&f.site_id==f.tower_id&&f.verified&&
      std::isfinite(f.stamp_s)&&f.stamp_s>0&&
      std::isfinite(f.confidence)&&f.confidence>=0.8&&f.confidence<=1.0&&
      !f.layers.empty()&&
      (f.top=="RED_UP"||f.top=="BLUE_UP"||f.top=="MIXED")&&f.layers.size()<=3&&f.layers.back()=="top200";
  }
  std::array<Slot,8> slots_{};
  // Revision one represents the initial, entirely unknown world.
  uint64_t revision_=1;
};
} // namespace nvwa

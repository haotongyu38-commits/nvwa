#pragma once
#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
namespace nvwa::tracking {
// Provisional camera-CAD-local orientation ONLY, never authoritative site yaw.
struct TopConsensus {
  int site_id=0;
  std::string orientation;
  double stamp=0;
  double confidence=0;
  int observations=0;
};
class TopOrientationConsensus {
public:
  explicit TopOrientationConsensus(int hits=3,double ttl=1.2,double min_conf=.6)
    : hits_(hits),ttl_(ttl),min_conf_(min_conf) {
    if(hits_<1||ttl_<=0||min_conf_<0||min_conf_>1)
      throw std::invalid_argument("bad top consensus parameters");
  }
  std::optional<TopConsensus> observe(int site,const std::string& direction,
                                      double stamp,double confidence) {
    if(site<1||site>8||direction.empty()||direction=="UNKNOWN"||
       !std::isfinite(stamp)||!std::isfinite(confidence)||
       confidence<min_conf_||confidence>1)return std::nullopt;
    auto& state=states_[site];
    if(state.observations && stamp<=state.stamp)return std::nullopt;
    if(state.orientation!=direction || stamp-state.stamp>ttl_) {
      state=TopConsensus{site,direction,stamp,confidence,1};
    } else {
      state.stamp=stamp;
      state.confidence=0.65*state.confidence+0.35*confidence;
      state.observations=std::min(1000,state.observations+1);
    }
    if(state.observations<hits_)return std::nullopt;
    return state;
  }
  std::optional<TopConsensus> stable(int site,double now)const {
    const auto it=states_.find(site);
    if(it==states_.end()||it->second.observations<hits_||
       now<it->second.stamp || now-it->second.stamp>ttl_)return std::nullopt;
    return it->second;
  }
private:
  std::map<int,TopConsensus> states_;
  int hits_;double ttl_,min_conf_;
};
} // namespace nvwa::tracking::tracking

#pragma once
#include <algorithm>
#include <cstddef>
#include <cmath>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
namespace nvwa {
// Provisional camera-CAD-local orientation ONLY, never authoritative site yaw.
struct TopConsensus {
  int site_id=0;
  std::string orientation;
  double stamp=0;
  double confidence=0;
  int observations=0;
  std::string camera_frame;
};
class TopOrientationConsensus {
public:
  explicit TopOrientationConsensus(int hits=3,double ttl=1.2,double min_conf=.6)
    : hits_(hits),ttl_(ttl),min_conf_(min_conf) {
    if(hits_<1||ttl_<=0||min_conf_<0||min_conf_>1)
      throw std::invalid_argument("bad top consensus parameters");
  }
  std::optional<TopConsensus> observe(int site,const std::string& direction,
                                      double stamp,double confidence,
                                      const std::string& camera_frame="__legacy__") {
    if(site<1||site>8||direction.empty()||direction=="UNKNOWN"||
       !std::isfinite(stamp)||!std::isfinite(confidence)||
       confidence<min_conf_||confidence>1)return std::nullopt;
    const std::string camera=camera_frame.empty()?"__legacy__":camera_frame;
    auto& state=states_[site][camera];
    if(state.observations && stamp<=state.stamp)return std::nullopt;
    if(state.orientation!=direction || stamp-state.stamp>ttl_) {
      state=TopConsensus{site,direction,stamp,confidence,1,camera};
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
    if(it==states_.end())return std::nullopt;
    std::optional<TopConsensus> selected;
    for(const auto& camera:it->second){
      const auto& state=camera.second;
      if(state.observations<hits_||now<state.stamp||now-state.stamp>ttl_)continue;
      if(!selected)selected=state;
      else if(selected->orientation!=state.orientation)return std::nullopt;
      else if(state.stamp>selected->stamp)selected=state;
    }
    return selected;
  }
  size_t invalidateCamera(const std::string& camera_frame){
    if(camera_frame.empty())return 0;
    size_t removed=0;
    for(auto site=states_.begin();site!=states_.end();){
      removed+=site->second.erase(camera_frame);
      if(site->second.empty())site=states_.erase(site);else ++site;
    }
    return removed;
  }
private:
  std::map<int,std::map<std::string,TopConsensus>> states_;
  int hits_;double ttl_,min_conf_;
};
} // namespace nvwa

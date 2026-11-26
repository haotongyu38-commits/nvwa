#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace nvwa {
// Site ID is persistent, detection_index is not. All coordinates in 'map'.
struct TowerSite {
  int id=-1;
  Eigen::Vector3d xyz=Eigen::Vector3d::Zero();
  double association_radius_m=0.65;
};
struct BlockDetection {
  Eigen::Vector3d map_xyz=Eigen::Vector3d::Zero(); // bottom-center CAD model origin
  int class_id=-1;                                  // red350 / blue350 / top200
  double score=0.0;
  double stamp_s=0.0;
  std::string camera_frame;                         // optical frame that supplied this observation
};
struct BlockObservation {
  Eigen::Vector3d xyz=Eigen::Vector3d::Zero();
  double last_stamp=0.0;
  double confidence=0.0;
  int consecutive_hits=0;
};
struct BlockTrack {
  int tower_id=-1;
  int track_id=-1; // local, not a global TF child
  int class_id=-1;
  Eigen::Vector3d xyz=Eigen::Vector3d::Zero();
  double last_stamp=0.0;
  double confidence=0.0;
  int consecutive_hits=0;
  std::map<std::string,BlockObservation> camera_observations;
};
class SiteTowerTracker {
public:
  explicit SiteTowerTracker(std::vector<TowerSite> sites,
                            double max_block_distance_m=0.18,
                            double ttl_s=2.0,
                            int min_hits=3)
      : sites_(std::move(sites)),max_block_distance_m_(max_block_distance_m),
        ttl_s_(ttl_s),min_hits_(min_hits) {
    if(max_block_distance_m_<=0 || ttl_s_<=0 || min_hits_<1)
      throw std::invalid_argument("invalid tracking parameters");
    std::map<int,bool> ids;
    for(const auto& site:sites_){
      if(site.id<1 || site.id>8 || ids.count(site.id) ||
         !site.xyz.allFinite() || site.association_radius_m<=0)
        throw std::invalid_argument("invalid tower-site prior");
      ids[site.id]=true;
    }
  }
  std::optional<int> siteFor(const Eigen::Vector3d& p) const {
    if(!p.allFinite())return std::nullopt;
    double nearest=INFINITY;
    int closest=-1;
    for(const auto& site:sites_) {
      const double distance=(p.head<2>()-site.xyz.head<2>()).norm();
      if(distance < site.association_radius_m && distance<nearest){
        nearest=distance;closest=site.id;
      }
    }
    if(closest<0)return std::nullopt;
    for(const auto& site:sites_)if(site.id!=closest){
      const double d=(p.head<2>()-site.xyz.head<2>()).norm();
      if(d < site.association_radius_m && std::abs(d-nearest)<0.05)
        return std::nullopt;
    }
    return closest;
  }
  std::optional<BlockTrack> observe(const BlockDetection& d) {
    if(d.class_id<0 || d.class_id>2 || d.score<0.1 || d.score>1.0 ||
       !std::isfinite(d.score) || !std::isfinite(d.stamp_s) ||
       !d.map_xyz.allFinite())return std::nullopt;
    const auto id=siteFor(d.map_xyz);
    if(!id)return std::nullopt;
    const std::string camera=d.camera_frame.empty()?"__legacy__":d.camera_frame;
    auto& blocklist=blocks_[*id];
    for(auto& track:blocklist){
      for(auto it=track.camera_observations.begin();it!=track.camera_observations.end();){
        if(d.stamp_s-it->second.last_stamp>ttl_s_)it=track.camera_observations.erase(it);
        else ++it;
      }
      recompute(track);
    }
    blocklist.erase(std::remove_if(blocklist.begin(),blocklist.end(),
      [](const BlockTrack& t){return t.camera_observations.empty();}),blocklist.end());
    double best=INFINITY;int match=-1;
    for(size_t i=0;i<blocklist.size();++i){
      const auto& t=blocklist[i];
      if(t.class_id!=d.class_id)continue;
      const auto own=t.camera_observations.find(camera);
      if(own!=t.camera_observations.end()&&d.stamp_s<=own->second.last_stamp)continue;
      const double distance=(t.xyz-d.map_xyz).norm();
      if(distance<max_block_distance_m_ && distance<best){best=distance;match=int(i);}
    }
    if(match<0){
      BlockTrack track;
      track.tower_id=*id;track.track_id=++next_track_id_;track.class_id=d.class_id;
      track.camera_observations[camera]=BlockObservation{d.map_xyz,d.stamp_s,d.score,1};
      recompute(track);blocklist.push_back(track);return track;
    }
    auto& track=blocklist[size_t(match)];
    auto observation=track.camera_observations.find(camera);
    if(observation==track.camera_observations.end()){
      track.camera_observations.emplace(camera,BlockObservation{d.map_xyz,d.stamp_s,d.score,1});
    }else{
      auto& o=observation->second;const double alpha=.35;
      o.xyz=(1-alpha)*o.xyz+alpha*d.map_xyz;
      o.confidence=(1-alpha)*o.confidence+alpha*d.score;
      o.last_stamp=d.stamp_s;o.consecutive_hits=std::min(o.consecutive_hits+1,1000);
    }
    recompute(track);return track;
  }
  // A frame-level invalidation removes only the failed camera's contribution.
  // Other cameras' independent observations and hit counts remain available.
  size_t invalidateCamera(const std::string& camera_frame){
    if(camera_frame.empty())return 0;
    size_t removed=0;
    for(auto& site:blocks_){
      for(auto& track:site.second){
        removed+=track.camera_observations.erase(camera_frame);
        recompute(track);
      }
      site.second.erase(std::remove_if(site.second.begin(),site.second.end(),
        [](const BlockTrack& t){return t.camera_observations.empty();}),site.second.end());
    }
    return removed;
  }
  std::vector<BlockTrack> confirmed(int tower_id,double now) const {
    auto it=blocks_.find(tower_id);
    if(it==blocks_.end())return {};
    std::vector<BlockTrack> out;
    for(const auto& stored:it->second){
      BlockTrack t=stored;
      for(auto obs=t.camera_observations.begin();obs!=t.camera_observations.end();){
        if(now<obs->second.last_stamp||now-obs->second.last_stamp>ttl_s_)
          obs=t.camera_observations.erase(obs);
        else ++obs;
      }
      if(t.camera_observations.empty())continue;
      recompute(t);
      bool confirmed_camera=false;
      for(const auto& obs:t.camera_observations)
        if(obs.second.consecutive_hits>=min_hits_)confirmed_camera=true;
      if(confirmed_camera)out.push_back(std::move(t));
    }
    std::sort(out.begin(),out.end(),[](const auto& a,const auto& b){
      return a.xyz.z()<b.xyz.z();
    });
    return out;
  }
  const std::vector<TowerSite>& sites() const {return sites_;}
private:
  static void recompute(BlockTrack& track){
    if(track.camera_observations.empty()){
      track.xyz.setZero();track.last_stamp=0;track.confidence=0;track.consecutive_hits=0;return;
    }
    Eigen::Vector3d sum=Eigen::Vector3d::Zero();double total=0;
    track.last_stamp=0;track.confidence=0;track.consecutive_hits=0;
    for(const auto& item:track.camera_observations){
      const auto& o=item.second;
      const double weight=std::max(.01,o.confidence)*double(std::max(1,o.consecutive_hits));
      sum+=weight*o.xyz;total+=weight;
      track.last_stamp=std::max(track.last_stamp,o.last_stamp);
      track.confidence=std::max(track.confidence,o.confidence);
      track.consecutive_hits=std::max(track.consecutive_hits,o.consecutive_hits);
    }
    if(total>0)track.xyz=sum/total;
  }
  std::vector<TowerSite> sites_;
  std::map<int,std::vector<BlockTrack>> blocks_;
  double max_block_distance_m_,ttl_s_;
  int min_hits_=3,next_track_id_=0;
};
} // namespace nvwa_common

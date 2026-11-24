#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <vector>

namespace nvwa::tracking {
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
};
struct BlockTrack {
  int tower_id=-1;
  int track_id=-1; // local, not a global TF child
  int class_id=-1;
  Eigen::Vector3d xyz=Eigen::Vector3d::Zero();
  double last_stamp=0.0;
  double confidence=0.0;
  int consecutive_hits=0;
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
    // Refuse ambiguous site matches rather than switching identity.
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
    auto& blocklist=blocks_[*id];
    blocklist.erase(std::remove_if(blocklist.begin(),blocklist.end(),
      [&](const BlockTrack& t){return d.stamp_s-t.last_stamp>ttl_s_;}),
      blocklist.end());
    double best=INFINITY;int match=-1;
    for(size_t i=0;i<blocklist.size();++i){
      const auto& t=blocklist[i];
      if(t.class_id!=d.class_id || d.stamp_s<=t.last_stamp)continue;
      const double distance=(t.xyz-d.map_xyz).norm();
      if(distance<max_block_distance_m_ && distance<best){best=distance;match=int(i);}
    }
    if(match<0){
      BlockTrack new_track;
      new_track.tower_id=*id;
      new_track.track_id=++next_track_id_;
      new_track.class_id=d.class_id;
      new_track.xyz=d.map_xyz;
      new_track.last_stamp=d.stamp_s;
      new_track.confidence=d.score;
      new_track.consecutive_hits=1;
      blocklist.push_back(new_track);
      return new_track;
    }
    auto& t=blocklist[size_t(match)];
    const double alpha=0.35;
    t.xyz=(1-alpha)*t.xyz+alpha*d.map_xyz;
    t.confidence=(1-alpha)*t.confidence+alpha*d.score;
    t.last_stamp=d.stamp_s;
    t.consecutive_hits=std::min(t.consecutive_hits+1,1000);
    return t;
  }
  std::vector<BlockTrack> confirmed(int tower_id,double now) const {
    auto it=blocks_.find(tower_id);
    if(it==blocks_.end())return {};
    std::vector<BlockTrack> out;
    for(const auto& t:it->second)
      if(t.consecutive_hits>=min_hits_ && now-t.last_stamp>=0 &&
         now-t.last_stamp<=ttl_s_)out.push_back(t);
    std::sort(out.begin(),out.end(),[](const auto& a,const auto& b){
      return a.xyz.z()<b.xyz.z();
    });
    return out;
  }
  const std::vector<TowerSite>& sites() const {return sites_;}
private:
  std::vector<TowerSite> sites_;
  std::map<int,std::vector<BlockTrack>> blocks_;
  double max_block_distance_m_,ttl_s_;
  int min_hits_=3,next_track_id_=0;
};
} // namespace nvwa::tracking::tracking

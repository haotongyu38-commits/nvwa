// B129 image-space stabiliser for diagnostic overlays.
//
// The plane-boundary overlay is derived from per-frame RANSAC, so its
// corners move by several pixels even when nothing in the scene moved.
// Smoothing the *projected* points (never the geometry) removes that
// shimmer while leaving every geometric decision untouched.
//
// The one rule that matters: a small step is noise and is filtered, a large
// step is real camera or object motion and is followed immediately. Without
// that split, stabilisation turns into lag exactly when the camera moves.
#pragma once
#include <cmath>
#include <map>
#include <utility>
#include <opencv2/core/types.hpp>

namespace nvwa {

class ImageStabilizer {
 public:
  // alpha: weight of the new observation. snap_px: displacement above which
  // the filter snaps instead of smoothing (real motion, not noise).
  cv::Point2f filter(int key,int slot,const cv::Point2f& obs,float alpha=0.45f,float snap_px=28.f){
    const auto at=std::make_pair(key,slot);
    const auto it=state_.find(at);
    if(it==state_.end()){state_[at]=obs;return obs;}
    const cv::Point2f prev=it->second;
    const float d=std::hypot(obs.x-prev.x,obs.y-prev.y);
    if(d>snap_px){state_[at]=obs;return obs;}     // real motion: follow it
    cv::Point2f out(alpha*obs.x+(1.f-alpha)*prev.x,alpha*obs.y+(1.f-alpha)*prev.y);
    state_[at]=out;
    return out;
  }
  void forget(int key){
    for(auto it=state_.begin();it!=state_.end();)it=it->first.first==key?state_.erase(it):std::next(it);
  }
  void reset(){state_.clear();}
  size_t tracked()const{return state_.size();}

 private:
  std::map<std::pair<int,int>,cv::Point2f> state_;
};

}  // namespace nvwa

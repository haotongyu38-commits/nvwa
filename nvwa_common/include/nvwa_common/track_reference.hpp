#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
namespace nvwa {
// Row-major rigid transform from optical coordinates to a short-term
// fixed reference. No ROS dependency; only acquisition-time TF is accepted.
struct TrackReferencePose {
  bool valid=false;
  std::array<double,9> rotation{1,0,0,0,1,0,0,0,1};
  std::array<double,3> translation{};
  bool usable()const{
    if(!valid)return false;
    for(double v:rotation)if(!std::isfinite(v))return false;
    for(double v:translation)if(!std::isfinite(v))return false;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j){
      double d=0;for(int k=0;k<3;++k)d+=rotation[3*i+k]*rotation[3*j+k];
      if(std::abs(d-(i==j?1.:0.))>1e-5)return false;
    }
    const auto& r=rotation;
    const double det=r[0]*(r[4]*r[8]-r[5]*r[7])-r[1]*(r[3]*r[8]-r[5]*r[6])+r[2]*(r[3]*r[7]-r[4]*r[6]);
    return std::abs(det-1.)<1e-5;
  }
  std::array<double,3> inverse(const std::array<double,3>& p)const{
    std::array<double,3> out{};
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)out[i]+=rotation[3*j+i]*(p[j]-translation[j]);
    return out;
  }
  std::array<double,3> apply(const std::array<double,3>& p)const{
    auto out=translation;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)out[i]+=rotation[3*i+j]*p[j];
    return out;
  }
};
struct TrackReferenceState {
  bool world=false,changed=false;
  uint64_t epoch=0;
  std::string reason;
};
class TrackReference {
  TrackReferencePose previous_;
  std::string optical_,fixed_;
  int64_t stamp_=0;
  uint64_t epoch_=0;
  bool world_=false;
public:
  // Reset identity but keep epoch monotonic within the process.
  void reset(){stamp_=0;world_=false;optical_.clear();fixed_.clear();}
  TrackReferenceState update(int64_t stamp,const std::string& optical,const std::string& fixed,
      const TrackReferencePose& pose){
    const bool world=stamp>0&&!optical.empty()&&!fixed.empty()&&fixed!=optical&&pose.usable();
    std::string reason;
    if(stamp_<=0)reason="START";
    else if(stamp<=stamp_)reason="NON_MONOTONIC_STAMP";
    else if(optical!=optical_||fixed!=fixed_)reason="FRAME_CHANGED";
    else if(stamp-stamp_>120000000LL)reason="ACQUISITION_GAP";
    else if(world!=world_)reason=world?"TF_RECOVERED":"TF_LOST";
    else if(world){
      double ds=0,tr=0;
      for(int i=0;i<3;++i){const double d=pose.translation[i]-previous_.translation[i];ds+=d*d;}
      for(int i=0;i<9;++i)tr+=pose.rotation[i]*previous_.rotation[i];
      const double angle=std::acos(std::clamp((tr-1.)*.5,-1.,1.));
      // Conservative discontinuity guard, not an odometry quality proof.
      // Allow up to 5 m/s and 360 deg/s plus bounded per-frame slack.
      const double dt=(stamp-stamp_)*1e-9;
      if(std::sqrt(ds)>.10+5.*dt||angle>.15+6.283185307179586*dt)reason="TF_JUMP";
    }
    const bool changed=!reason.empty();
    if(changed)++epoch_;
    stamp_=stamp;optical_=optical;fixed_=fixed;world_=world;previous_=pose;
    return {world,changed,epoch_,changed?reason:(world?"ODOM":"OPTICAL_LOCAL")};
  }
};
}

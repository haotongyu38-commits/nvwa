#pragma once

#include <nvwa_common/yolo_seg_decode.hpp>
#include <nvwa_common/track_reference.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace nvwa::b132 {

// Limit same-pixel temporal depth to a small measured camera displacement.
// Test a conservative 1.5 m near surface and the four image-ray corners.
inline bool pairDepthCameraStationary(const TrackReferencePose& now,const TrackReferencePose& previous){
  if(!now.usable()||!previous.usable())return false;
  for(double x:{-.9,.9})for(double y:{-.6,.6}){
    const std::array<double,3> p{{x,y,1.5}};
    const auto q=previous.inverse(now.apply(p));
    double squared=0.;
    for(int k=0;k<3;++k)squared+=(q[k]-p[k])*(q[k]-p[k]);
    if(squared>.000009)return false;
  }
  return true;
}

// The geometry worker keeps only the latest frames. With processing slower
// than the 30 Hz camera, adjacent processed samples can skip one acquisition.
// Same-pixel fusion remains guarded by common native-mask interiors and depth.
inline bool sameStaticPairMasks(const std::array<SegInstance,2>& current,
                                const std::array<SegInstance,2>& previous,
                                int width,int height){
  if(width<=0||width>4096||height<=0||height>4096)return false;
  for(size_t layer=0;layer<current.size();++layer){
    const auto& a=current[layer];
    const auto& b=previous[layer];
    if(a.box.class_id!=b.box.class_id||!(bboxIoU(a.box,b.box)>=.72f)||
       a.mask.size()!=size_t(width)*height||b.mask.size()!=a.mask.size())return false;
    const auto valid=[&](const PoseBox& box){
      return box.x1>=0&&box.y1>=0&&box.x2<=width&&box.y2<=height&&box.x2>box.x1&&box.y2>box.y1;
    };
    if(!valid(a.box)||!valid(b.box))return false;
    const int x0=int(std::floor(std::min(a.box.x1,b.box.x1)));
    const int y0=int(std::floor(std::min(a.box.y1,b.box.y1)));
    const int x1=int(std::ceil(std::max(a.box.x2,b.box.x2)));
    const int y1=int(std::ceil(std::max(a.box.y2,b.box.y2)));
    if((x1-x0)*(y1-y0)>90000)return false;
    size_t overlap=0,union_count=0,area_a=0,area_b=0;
    for(int y=y0;y<y1;y+=2)for(int x=x0;x<x1;x+=2){
      const size_t i=size_t(y)*width+x;
      const bool av=a.mask[i]!=0,bv=b.mask[i]!=0;
      area_a+=av;area_b+=bv;
      overlap+=av&&bv;
      union_count+=av||bv;
    }
    if(union_count<100||area_a<50||area_b<50||
       double(overlap)/double(union_count)<.72||
       double(overlap)/double(std::min(area_a,area_b))<.84)return false;
  }
  return true;
}

inline bool pairDepthSequenceGapsAllowed(uint64_t now,uint64_t recent,uint64_t older){
  return older>0&&recent>older&&now>recent&&now-recent<=2&&recent-older<=2;
}

inline bool consecutivePairDepthFrames(int64_t now,int64_t recent,int64_t older){
  return older>0&&recent>older&&now>recent&&
    now-recent<=75000000LL&&recent-older<=75000000LL&&now-older<=140000000LL;
}

inline double staticPairDepthMedian(double current,double recent,double older){
  const auto valid=[](double z){return std::isfinite(z)&&z>=.25&&z<=4.;};
  if(!valid(current)||!valid(recent)||!valid(older)||
     std::abs(recent-current)>.110||std::abs(older-current)>.110)return current;
  std::array<double,3> z{{current,recent,older}};
  std::sort(z.begin(),z.end());
  return std::abs(z[1]-current)<=.065?z[1]:current;
}

} // namespace nvwa::b132

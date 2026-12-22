#pragma once

#include <nvwa_common/yolo_seg_decode.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace nvwa::b132 {

// Compare the native masks, not just rectangles. During camera movement two
// nearly identical boxes can still describe different pixels around a seam.
inline bool sameStaticPairMasks(const std::array<SegInstance,2>& current,
                                const std::array<SegInstance,2>& previous,
                                int width,int height){
  if(width<=0||width>4096||height<=0||height>4096)return false;
  for(size_t layer=0;layer<current.size();++layer){
    const auto& a=current[layer];
    const auto& b=previous[layer];
    if(a.box.class_id!=b.box.class_id||!(bboxIoU(a.box,b.box)>=.92f)||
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
    size_t overlap=0,coverage=0;
    for(int y=y0;y<y1;y+=2)for(int x=x0;x<x1;x+=2){
      const size_t i=size_t(y)*width+x;
      overlap+=a.mask[i]&&b.mask[i];
      coverage+=a.mask[i]||b.mask[i];
    }
    if(coverage<100||overlap<.96*coverage)return false;
  }
  return true;
}

inline bool consecutivePairDepthFrames(int64_t now,int64_t recent,int64_t older){
  return older>0&&recent>older&&now>recent&&
    now-recent<=55000000LL&&recent-older<=55000000LL&&now-older<=100000000LL;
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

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

// Pair depth uses the calibrated, aligned color grid. Unsupported distortion
// leaves motion fusion unavailable.
struct PairDepthProjection {
  double fx=0.,fy=0.,cx=0.,cy=0.;
  std::array<double,8> d{};

  std::array<double,2> pixel(const std::array<double,3>& p)const{
    const double x=p[0]/p[2],y=p[1]/p[2],r2=x*x+y*y;
    const double radial=(1.+r2*(d[0]+r2*(d[1]+r2*d[4])))/
      (1.+r2*(d[5]+r2*(d[6]+r2*d[7])));
    return {fx*(x*radial+2.*d[2]*x*y+d[3]*(r2+2.*x*x))+cx,
      fy*(y*radial+d[2]*(r2+2.*y*y)+2.*d[3]*x*y)+cy};
  }
};

inline bool pairDepthMotionBounded(const TrackReferencePose& current,const TrackReferencePose& previous){
  if(!current.usable()||!previous.usable())return false;
  const auto offset=previous.inverse(current.translation);
  const double distance2=offset[0]*offset[0]+offset[1]*offset[1]+offset[2]*offset[2];
  double trace=0.;
  for(size_t i=0;i<9;++i)trace+=current.rotation[i]*previous.rotation[i];
  return distance2<=.12*.12&&trace>=1.+2.*std::cos(.14);
}

inline bool compatiblePairDepthLayers(const std::array<SegInstance,2>& current,
    const std::array<SegInstance,2>& previous,int width,int height){
  if(width<3||height<3||width>4096||height>4096)return false;
  for(int k=0;k<2;++k)
    if(current[k].box.class_id!=previous[k].box.class_id||
       current[k].mask.size()!=size_t(width)*height||
       previous[k].mask.size()!=current[k].mask.size())return false;
  return true;
}

// The reader must return a depth only from the same observed surface.
// Convert historical Z back to the current optical frame before comparing.
template<class Depth>
inline double reprojectSurfaceDepth(const std::array<double,3>& point,int current_x,int current_y,
    int width,int height,
    const PairDepthProjection& camera,const TrackReferencePose& current,
    const TrackReferencePose& previous,Depth depth){
  const auto predicted=previous.inverse(current.apply(point));
  if(!(predicted[2]>=.25&&predicted[2]<=4.))return 0.;
  const auto uv=camera.pixel(predicted);
  if(!(uv[0]>=1.&&uv[0]<=width-2.&&uv[1]>=1.&&uv[1]<=height-2.))return 0.;
  const int x=int(std::lround(uv[0])),y=int(std::lround(uv[1]));
  const double z=depth(x,y);
  if(!(z>=.25&&z<=4.)||std::abs(z-predicted[2])>.110)return 0.;
  const double scale=z/predicted[2];
  const auto back=current.inverse(previous.apply({predicted[0]*scale,predicted[1]*scale,z}));
  if(!(back[2]>=.25&&back[2]<=4.)||std::abs(back[2]-point[2])>.110)return 0.;
  const auto round_trip=camera.pixel(back);
  if(!(std::hypot(round_trip[0]-current_x,round_trip[1]-current_y)<=2.5))return 0.;
  return back[2];
}

// Historical samples must be inside the same layer, clear of the other
// layer and of the mask boundary on the native raster.
template<class Depth>
inline double reprojectPairDepth(const std::array<double,3>& point,int current_x,int current_y,
    int layer,const std::array<SegInstance,2>& masks,int width,int height,
    const PairDepthProjection& camera,const TrackReferencePose& current,
    const TrackReferencePose& previous,Depth depth){
  return reprojectSurfaceDepth(point,current_x,current_y,width,height,camera,current,previous,
    [&](int x,int y){
      const size_t center=size_t(y)*width+x;
      for(size_t i:{center,center-1,center+1,center-width,center+width}){
        if(!masks[layer].mask[i]||masks[1-layer].mask[i])return 0.;
      }
      return double(depth(x,y));
    });
}

} // namespace nvwa::b132

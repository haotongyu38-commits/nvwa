#pragma once
#include <nvwa_common/b132_native_crop.hpp>

namespace nvwa::b132 {
// Reserve the native pixels above two observed bases for a 200mm token.
inline std::optional<zoom128::Tile> topAwareNativeCrop(
    const PoseBox& lower,const PoseBox& upper,int width,int height) {
  auto search=upper;
  search.y1=std::max(0.f,upper.y1-.75f*(upper.y2-upper.y1));
  const int limit=std::min(width,height)+1;
  return tightNativeCrop(lower,&search,0.,width,height,{0,0,limit,limit});
}
// This admits a current model mask to geometry, never certifies a top.
template<class Depth>
bool currentRoiTop(const SegInstance& top,const PoseBox& upper,
    int width,int height,double fy,Depth depth) {
  const auto& b=top.box;
  if(width<32||height<32||!(fy>0.)||!std::isfinite(fy)||
     b.class_id!=2||b.score<.50||b.score>1.||
     top.mask.size()!=size_t(width)*height||
     !std::isfinite(b.x1)||!std::isfinite(b.y1)||
     !std::isfinite(b.x2)||!std::isfinite(b.y2)||
     b.x1<0||b.y1<0||b.x2>width||b.y2>height||
     b.x2-b.x1<16||b.y2-b.y1<16||
     upper.x2<=upper.x1||upper.y2<=upper.y1)return false;
  const double uw=upper.x2-upper.x1,uh=upper.y2-upper.y1;
  const double overlap=std::max(0.,std::min(double(b.x2),double(upper.x2))-
    std::max(double(b.x1),double(upper.x1)));
  if(overlap<.55*std::min(uw,double(b.x2-b.x1))||
     (b.y1+b.y2)*.5>upper.y1||b.y2<upper.y1-.35*uh||
     b.y2>upper.y1+.20*uh||b.y2-b.y1>.85*uh||
     b.x2-b.x1>1.10*uw)return false;
  std::vector<double> values;
  int probes=0;
  const int step=std::max(1,int(std::ceil(std::sqrt(
    double((b.x2-b.x1)*(b.y2-b.y1))/256.))));
  for(int y=int(std::ceil(b.y1));y<int(b.y2);y+=step)
    for(int x=int(std::ceil(b.x1));x<int(b.x2);x+=step){
      if(!top.mask[size_t(y)*width+x])continue;
      ++probes;const double z=depth(x,y);
      if(std::isfinite(z)&&z>=.30&&z<=4.)values.push_back(z);
    }
  if(values.size()<24||values.size()<.60*probes)return false;
  std::sort(values.begin(),values.end());const double z=values[values.size()/2];
  if(std::count_if(values.begin(),values.end(),[&](double v){return std::abs(v-z)<=.15;})<.80*values.size())return false;
  std::vector<double> upper_depth;
  for(int row=0;row<3;++row)for(int col=0;col<3;++col){
    const int x=int(upper.x1+(.3+.2*col)*uw),y=int(upper.y1+(.3+.2*row)*uh);
    if(x<0||y<0||x>=width||y>=height)continue;
    const double v=depth(x,y);
    if(std::isfinite(v)&&v>=.30&&v<=4.)upper_depth.push_back(v);
  }
  if(upper_depth.size()<5)return false;
  std::sort(upper_depth.begin(),upper_depth.end());
  if(std::abs(z-upper_depth[upper_depth.size()/2])>.28)return false;
  const double mh=(b.y2-b.y1)*z/fy,mw=(b.x2-b.x1)*z/fy;
  return mh>=.08&&mh<=.30&&mw>=.08&&mw<=.40;
}
} // namespace nvwa::b132

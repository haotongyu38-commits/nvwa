#pragma once
#include <nvwa_common/b132_native_crop.hpp>
#include <algorithm>
#include <cmath>
#include <cstddef>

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
// A depth-derived top mask may refine a same-object Seg mask only when it
// retains most of the old pixels and adds a meaningful amount of coherent
// current-depth support. The caller must already have passed poseDepthTop()
// and currentRoiTop(); this helper never certifies metric geometry.
inline bool preferPoseDepthTopReplacement(const SegInstance& candidate,
    const SegInstance& existing,int width,int height){
  if(width<32||height<32||width>4096||height>4096||
     candidate.box.class_id!=2||existing.box.class_id!=2||
     !std::isfinite(candidate.box.score)||candidate.box.score<.85f||
     candidate.mask.size()!=size_t(width)*height||
     existing.mask.size()!=size_t(width)*height)return false;
  size_t candidate_points=0,existing_points=0,retained_points=0;
  for(size_t i=0,n=size_t(width)*height;i<n;++i){
    const bool fresh=candidate.mask[i]!=0,old=existing.mask[i]!=0;
    candidate_points+=fresh;existing_points+=old;retained_points+=fresh&&old;
  }
  if(existing_points<64||candidate_points<64)return false;
  // Require >=10% more current-depth pixels while preserving >=70% of the
  // original Seg support. This is a mask-quality comparison, not a CAD gate.
  return candidate_points*10>=existing_points*11&&
    retained_points*10>=existing_points*7;
}
// A current model proposal can be reported while its metric shape is unknown.
inline bool currentTopPose(const PoseBox& box,const PoseBox& upper,int w,int h){
  if(box.class_id!=2||!std::isfinite(box.score)||box.score<.90||box.score>1.||
     !std::isfinite(box.x1)||!std::isfinite(box.y1)||!std::isfinite(box.x2)||!std::isfinite(box.y2)||
     !std::isfinite(upper.x1)||!std::isfinite(upper.y1)||!std::isfinite(upper.x2)||!std::isfinite(upper.y2)||
     box.x1<0||box.y1<0||box.x2>w||box.y2>h||box.x2-box.x1<16||box.y2-box.y1<16||
     upper.x2<=upper.x1||upper.y2<=upper.y1)return false;
  const double uw=upper.x2-upper.x1,uh=upper.y2-upper.y1;
  const double bw=box.x2-box.x1,bh=box.y2-box.y1;
  const double overlap=std::max(0.,std::min(double(box.x2),double(upper.x2))-
    std::max(double(box.x1),double(upper.x1)));
  return bw>=.25*uw&&bw<=.90*uw&&bh>=.25*uh&&bh<=.85*uh&&
    overlap>=.55*std::min(uw,bw)&&(box.y1+box.y2)*.5<upper.y1&&
    box.y2>=upper.y1-.35*uh&&box.y2<=upper.y1+.20*uh;
}
// A YOLO pose top is a model proposal. Native depth supplies its observed
// surface when the segmentation network misses that object.
template<class Depth>
std::optional<SegInstance> poseDepthTop(const PoseBox& box,const PoseBox& upper,
    int width,int height,double fy,Depth depth,const char** reason=nullptr){
  const auto reject=[&](const char* why)->std::optional<SegInstance>{
    if(reason)*reason=why;return {};
  };
  if(width<32||height<32||width>4096||height>4096||!(fy>0.)||
     box.class_id!=2||box.score<.85||box.score>1.||
     !std::isfinite(box.x1)||!std::isfinite(box.y1)||
     !std::isfinite(box.x2)||!std::isfinite(box.y2)||
     box.x1<4||box.y1<4||box.x2>width-4||box.y2>height-4||
     box.x2-box.x1<16||box.y2-box.y1<16||
     box.y2>upper.y1+.20*(upper.y2-upper.y1)||
     (box.y1+box.y2)*.5>=upper.y1)return reject("POSE_POSITION_OR_SCORE");
  std::vector<double> seed;
  for(int y=0;y<10;++y)for(int x=0;x<10;++x){
    const double z=depth(int(box.x1+(.2+.6*(x+.5)/10)*(box.x2-box.x1)),
      int(box.y1+(.2+.6*(y+.5)/10)*(box.y2-box.y1)));
    if(std::isfinite(z)&&z>=.30&&z<=4.)seed.push_back(z);
  }
  if(seed.size()<50)return reject("POSE_DEPTH_SEED");
  std::sort(seed.begin(),seed.end());const double center=seed[seed.size()/2];
  const double band=.025+.003*center*center;
  if(std::count_if(seed.begin(),seed.end(),[&](double v){return std::abs(v-center)<=band;})<.70*seed.size())
    return reject("POSE_DEPTH_SPREAD");
  const double mh=(box.y2-box.y1)*center/fy,mw=(box.x2-box.x1)*center/fy;
  if(mh<.08||mh>.30||mw<.08||mw>.40)return reject("POSE_DEPTH_SIZE");
  int edge_support=0;
  for(int side=0;side<4;++side){
    int valid=0,different=0;
    for(int k=0;k<7;++k){
      const double t=.15+.7*(k+.5)/7;
      const int x=int(side<2?(side?box.x2+3:box.x1-3):box.x1+t*(box.x2-box.x1));
      const int y=int(side>=2?(side==3?box.y2+3:box.y1-3):box.y1+t*(box.y2-box.y1));
      const double z=depth(x,y);
      if(std::isfinite(z)&&z>.15&&z<8.){++valid;different+=std::abs(z-center)>.08;}
    }
    if(valid>=3&&different>=.60*valid)++edge_support;
  }
  if(edge_support<1)return reject("POSE_DEPTH_BOUNDARY");
  SegInstance mask;mask.box=box;mask.mask.resize(size_t(width)*height);
  int points=0;
  for(int y=int(std::ceil(box.y1));y<int(box.y2);++y)
    for(int x=int(std::ceil(box.x1));x<int(box.x2);++x){
      const double z=depth(x,y);
      if(std::isfinite(z)&&std::abs(z-center)<=band){
        mask.mask[size_t(y)*width+x]=1;++points;
      }
    }
  if(points<64||!currentRoiTop(mask,upper,width,height,fy,depth))return reject("POSE_DEPTH_SUPPORT");
  if(reason)*reason="POSE_DEPTH_TOP";
  return mask;
}
} // namespace nvwa::b132

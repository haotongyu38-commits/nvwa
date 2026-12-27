#pragma once
#include <nvwa_common/b132_pose_partner.hpp>
#include <nvwa_common/zoom128_tiles.hpp>

namespace nvwa::b132 {
// Keep the existing unpaired-Seg slot and one dedicated primary crop.
// Two adjacent opportunities can yield a track without an additional pass.
inline bool sharedCropSlot(uint64_t sequence){return sequence%4>=2;}

// Reframe one existing top-aware crop. Keep the complete primary pair, its
// token search band and a margin. Never request another engine invocation.
template<class Depth,class Color>
std::optional<zoom128::Tile> sharedPoseCrop(
    const zoom128::Tile& tile,const PoseBox& lower,const PoseBox& upper,
    const std::vector<SegInstance>& masks,const std::vector<PoseBox>& poses,
    int w,int h,double fy,Depth depth,Color color){
  using namespace pose_partner;
  if(w<384||h<384||w>4096||h>4096||tile.w!=tile.h||tile.w<224||tile.w>640||
     tile.x<0||tile.y<0||tile.x>w-tile.w||tile.y>h-tile.h||
     !(fy>0.)||!std::isfinite(fy)||poses.size()>32||masks.size()>32)return {};
  for(const auto& b:{lower,upper})
    if(!inside(bounds(b),w,h)||!(b.score>=.8f&&b.score<=1.f)||b.class_id<0||b.class_id>1||
       b.x1<tile.x+5||b.y1<tile.y+5||b.x2>tile.x+tile.w-5||b.y2>tile.y+tile.h-5)return {};
  if(upper.y1>=lower.y1||upper.y2>=lower.y2)return {};
  // Only one independent uncovered block. Ignore small hypotheses, duplicates
  // of Seg and proposals already safely inside the original tile.
  const PoseBox* candidate=nullptr;
  for(const auto& p:poses){
    if(p.class_id<0||p.class_id>1||!(p.score>=.65f&&p.score<=1.f)||!inside(bounds(p),w,h))continue;
    if(p.x1>=tile.x+5&&p.x2<=tile.x+tile.w-5&&p.y1>=tile.y+5&&p.y2<=tile.y+tile.h-5)continue;
    if(std::any_of(masks.begin(),masks.end(),[&](const auto& m){
      return bboxIoU(p,m.box)>.20f||zoom128::conflicts(p,m.box);
    }))continue;
    if(candidate)return {};
    candidate=&p;
  }
  if(!candidate)return {};
  const auto& p=*candidate;
  ObservedLayer block{-1,p.class_id,kPoseRgbdSource,bounds(p),p.score};
  if(!surface(block,depth,color)||block.depth<1.)return {};
  const double scale=block.depth/fy;
  const double bw=(p.x2-p.x1)*scale,bh=(p.y2-p.y1)*scale;
  // These broad extents only request inference. A rolled camera can make
  // the axis-aligned silhouette much wider and taller than the physical cube.
  if(bw<.22||bw>.66||bh<.22||bh>.66)return {};
  const double pitch=.35/scale,cx=.5*(p.x1+p.x2),cy=.5*(p.y1+p.y2)-pitch;
  const double r=.30*pitch;
  ObservedLayer probe;
  probe.source=kPoseRgbdSource;probe.color=p.class_id;probe.box={cx-r,cy-r,cx+r,cy+r};
  if(!inside(probe.box,w,h))return {};
  for(const auto& m:masks)
    if(intersection(probe.box,bounds(m.box))>.25*area(probe.box))return {};
  if(!surface(probe,depth,color)||std::abs(block.depth-probe.depth)>.15)return {};
  const double pad=std::max(12.,.12*(upper.y2-upper.y1));
  const double top=upper.y1-.75*(upper.y2-upper.y1);
  const double margin=std::max(10.,.40*pitch);
  const int x0=std::max(0,int(std::floor(std::min({lower.x1-pad,upper.x1-pad,p.x1-margin}))));
  const int x1=std::min(w,int(std::ceil(std::max({lower.x2+pad,upper.x2+pad,p.x2+margin}))));
  const int y0=std::max(0,int(std::floor(std::min(top-pad,cy-.95*pitch))));
  const int y1=std::min(h,int(std::ceil(std::max(lower.y2+pad,p.y2+pad))));
  const int side=std::max({tile.w,x1-x0,y1-y0});
  if(side>std::min({640,w,h})||side*8>tile.w*9)return {};
  const int x=std::clamp(tile.x-(side-tile.w)/2,std::max(0,x1-side),std::min(w-side,x0));
  const int y=std::clamp(tile.y-(side-tile.h)/2,std::max(0,y1-side),std::min(h-side,y0));
  return zoom128::Tile{x,y,side,side};
}
} // namespace nvwa::b132

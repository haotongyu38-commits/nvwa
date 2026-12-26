#pragma once
#include <limits>
#include <nvwa_common/b130_seam_core.hpp>
#include <nvwa_common/b132_observed_tower.hpp>

namespace nvwa::b132 {
// Current, visible part of a far same-color pair. A foreground edge below
// the lower mask is only an occlusion cue. Require a separate, distributed
// RGB groove at the measured interface, and valid depth on both sides.
// This is a detection aid only. No completed cuboid, pose or contact.
template<class Depth,class Color>
bool occludedSeam(const PairObservation& p,const std::vector<SegInstance>& masks,
    int w,int h,double fy,Depth depth,Color color){
  const auto& low=p.layer[0];const auto& high=p.layer[1];
  if(w<32||h<32||w>4096||h>4096||!(fy>0.)||!std::isfinite(fy)||
     low.source!=0||high.source!=0||low.index==high.index||low.index<0||high.index<0||
     size_t(std::max(low.index,high.index))>=masks.size()||low.color!=high.color||
     !(low.depth>=1.5&&low.depth<=4.&&std::abs(low.depth-high.depth)<=.15))return false;
  for(const auto& l:p.layer){
    const auto& m=masks[l.index];
    if(m.mask.size()!=size_t(w)*h||m.box.class_id!=l.color||l.color<0||l.color>1||
       !(m.box.score>=.80&&m.box.score<=1.)||l.valid_fraction<.60||l.vertical_clipped||
       !(l.box[0]>=0&&l.box[1]>=0&&l.box[2]<=w&&l.box[3]<=h&&area(l.box)>0.))return false;
    const double width=(l.box[2]-l.box[0])*l.depth/fy;
    if(width<.26||width>.54)return false;
  }
  const double span=(high.box[3]-high.box[1])*high.depth/fy;
  const double visible=(low.box[3]-low.box[1])*low.depth/fy;
  if(span<.27||span>.47||visible<.18||visible>.42)return false;
  const auto& lower=masks[low.index].mask;const auto& upper=masks[high.index].mask;
  const double left=std::max(low.box[0],high.box[0]),right=std::min(low.box[2],high.box[2]);
  if(right-left<40)return false;

  b130_seam::Profile profile{};
  int blockers=0,groups=0;
  for(int i=0;i<b130_seam::stations;++i){
    const int x=int(left+(right-left)*(.15+.70*i/(b130_seam::stations-1)));
    const auto at=[&](int y){return size_t(y)*w+x;};
    int a=int(low.box[1]),b=int(std::ceil(high.box[3]))-1,last=int(std::ceil(low.box[3]))-1;
    while(a<=last&&!lower[at(a)])++a;
    while(last>a&&!lower[at(last)])--last;
    while(b>=int(high.box[1])&&!upper[at(b)])--b;
    if((last-a)*low.depth/fy<.14||std::abs(a-b)*low.depth/fy>.055)continue;
    const int edge=(a+b)/2,delta=std::clamp(int(std::round(.04*fy/low.depth)),4,18);
    if(edge<12||edge+12>=h||last+delta>=h||last-delta<0)continue;
    const double inside=depth(x,last-delta),outside=depth(x,last+delta);
    if(lower[at(last-delta)]&&std::abs(inside-low.depth)<=.16&&
       outside>.15&&outside<std::min(inside,low.depth)-.15){
      ++blockers;groups|=1<<(i/5);
    }
    for(int k=0;k<b130_seam::offsets;++k){
      const int y=edge+k-12;
      if(!lower[at(y)]&&!upper[at(y)])continue;
      const auto rgb=color(x,y);
      const int r=rgb[0],g=rgb[1],blue=rgb[2];
      const bool material=low.color==0?r>1.25*std::max(g,blue):blue>1.25*std::max(r,g);
      const double z=depth(x,y);
      if(material&&std::max(r,blue)>=45&&std::abs(z-p.depth)<=.22)
        profile[k][i]={.299*r+.587*g+.114*blue,true};
    }
  }
  if(blockers<9||groups!=7)return false;
  // Missing samples must not be read as a black groove.
  for(auto& row:profile)for(auto& v:row)if(!v.valid)v.luma=std::numeric_limits<double>::quiet_NaN();
  auto seam=b130_seam::findSeam(profile);
  if(!seam.valid)seam=b130_seam::findBandStep(profile);
  if(!seam.valid)return false;
  int complete=0;
  for(int i=0;i<b130_seam::stations;++i){
    bool ok=true;
    for(int j=-3;j<=3;++j)ok=ok&&profile[12+seam.offset+j][i].valid;
    complete+=ok;
  }
  return complete>=9;
}
} // namespace nvwa::b132

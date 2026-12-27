#pragma once
#include <nvwa_common/b132_pose_partner.hpp>

namespace nvwa::b132 {
// The network sometimes assigns different red/blue labels to the same block.
// Resolve only a *paired observation's* colour. Neither mask, the native
// labels, the score, the contact vote nor the CAD measurement is changed.
template<class Depth,class Color>
bool checkPairMaterial(PairObservation& p,const std::vector<SegInstance>& masks,
                       int w,int h,double fy,Depth depth,Color color){
  if(w<32||h<32||w>4096||h>4096||!(fy>0.)||!std::isfinite(fy)||
     !(p.depth>=.30&&p.depth<=4.&&p.score>=.70&&p.score<=1.)||
     p.bottom_occluded||p.depth_unavailable||p.foreground_seam||p.material_checked||
     (p.code!="RB"&&p.code!="BR")||p.layer[0].index==p.layer[1].index||
     !(std::abs(p.layer[0].depth-p.layer[1].depth)<=.15))return false;
  for(int k=0;k<2;++k){
    const auto& l=p.layer[k];
    if(l.source!=0||l.index<0||size_t(l.index)>=masks.size()||l.vertical_clipped||
       !(l.score>=.70&&l.score<=1.&&l.depth>=.30&&l.depth<=4.)||
       l.color!=(p.code[k]=='B'))return false;
    const auto& m=masks[l.index];const auto& b=l.box;
    if(m.box.class_id!=l.color||pose_partner::bounds(m.box)!=b||m.mask.size()!=size_t(w)*h||
       !(b[0]>=0&&b[1]>=0&&b[2]<=w&&b[3]<=h&&b[2]-b[0]>=24&&b[3]-b[1]>=24&&
         (b[3]-b[1])*l.depth/fy>=.23))return false;
  }
  if(!maskContact(p.layer[0],p.layer[1],p.depth/fy))return false;
  int consensus=-1;
  for(int k=0;k<2;++k){
    const auto& l=p.layer[k];const auto& b=l.box;
    const auto& own=masks[l.index].mask;
    const auto& other=masks[p.layer[1-k].index].mask;
    int hits[2]{},zones[2]{},valid=0;
    for(int j=0;j<9;++j)for(int i=0;i<9;++i){
      const int x=int(b[0]+(b[2]-b[0])*(i+1)*.1);
      const int y=int(b[1]+(b[3]-b[1])*(j+1)*.1);
      const auto at=size_t(y)*w+x;
      if(!own[at]||other[at]||!(std::abs(depth(x,y)-l.depth)<=.16))continue;
      ++valid;
      const auto c=color(x,y);
      for(int id=0;id<2;++id){
        if(!pose_partner::dominantMaterial(c,id))continue;
        ++hits[id];zones[id]|=1<<((j/3)*3+i/3);
      }
    }
    const int id=hits[1]>hits[0];
    // Both interiors must agree independently, including every third in
    // both axes. A shadow, shared pixels or a single coloured edge can't vote.
    if(2*hits[id]<=81||5*hits[id]<4*valid||hits[1-id]>1||zones[id]!=0x1ff||
       (k&&id!=consensus))return false;
    consensus=id;
  }
  p.material_checked=true;
  p.layer[0].color=p.layer[1].color=consensus;
  p.code=consensus?"BB":"RR";
  return true;
}
} // namespace nvwa::b132

#pragma once
#include <nvwa_common/yolo_seg_decode.hpp>
namespace nvwa {
inline bool validMergeBox(const PoseBox& b){
  return std::isfinite(b.x1)&&std::isfinite(b.y1)&&std::isfinite(b.x2)&&std::isfinite(b.y2)&&b.x2>b.x1&&b.y2>b.y1;
}
inline double mergeArea(const PoseBox& b){return double(b.x2-b.x1)*(b.y2-b.y1);}
inline double mergeIntersection(const PoseBox& a,const PoseBox& b){
  return double(std::max(0.f,std::min(a.x2,b.x2)-std::max(a.x1,b.x1)))*
    std::max(0.f,std::min(a.y2,b.y2)-std::max(a.y1,b.y1));
}
// Same-frame distinct Seg base instances, not Pose count or absolute box size.
// Conservative preview filter. A separate, substantially independent top mask
// vetoes suppression. No class reassignment and no formal geometry authority.
inline bool mergedTopCandidate(const PoseBox& top,const std::vector<SegInstance>& seg,int w,int h){
  if(top.class_id!=2||!validMergeBox(top)||w<1||h<1||w>4096||h>4096||seg.size()>32)return false;
  auto t=top;
  t.x1=std::clamp(t.x1,0.f,float(w));t.x2=std::clamp(t.x2,0.f,float(w));
  t.y1=std::clamp(t.y1,0.f,float(h));t.y2=std::clamp(t.y2,0.f,float(h));
  if(!validMergeBox(t))return false;
  const double area=mergeArea(t);
  std::vector<size_t> ids;
  for(size_t i=0;i<seg.size();++i){
    const auto& b=seg[i].box;
    if((b.class_id==0||b.class_id==1)&&b.score>=.5f&&validMergeBox(b)&&
       seg[i].mask.size()==size_t(w)*h&&mergeIntersection(t,b)>=.55*mergeArea(b)&&
       mergeIntersection(t,b)>=.15*area)ids.push_back(i);
  }
  const int stride=std::max(4,int(std::ceil(std::sqrt(area/1600.))));
  const int x0=int(t.x1),y0=int(t.y1),x1=std::min(w,int(std::ceil(t.x2))),y1=std::min(h,int(std::ceil(t.y2)));
  for(size_t a=0;a<ids.size();++a)for(size_t b=a+1;b<ids.size();++b){
    const auto& m=seg[ids[a]];const auto& n=seg[ids[b]];
    if(bboxIoU(m.box,n.box)>.20f)continue;
    // Reject duplicate/contained boxes even across labels.
    if(mergeIntersection(m.box,n.box)>.30*std::min(mergeArea(m.box),mergeArea(n.box)))continue;
    size_t ma=0,mb=0,both=0,total=0;
    for(int y=y0;y<y1;y+=stride)for(int x=x0;x<x1;x+=stride){
      size_t q=size_t(y)*w+x;bool u=m.mask[q],v=n.mask[q];ma+=u;mb+=v;both+=u&&v;++total;
    }
    if(!total||ma<12||mb<12||double(both)>.12*std::min(ma,mb)||
       double(ma+mb-both)<.35*total||double(std::min(ma,mb))<.12*total)continue;
    // Include other distinct base masks when checking whether an apparent
    // large top mask has independent support. Four stacked bases must not
    // look like an independent top just because this pair covers only two.
    std::vector<size_t> group{ids[a],ids[b]};
    for(size_t id:ids){
      if(std::find(group.begin(),group.end(),id)!=group.end())continue;
      bool distinct=true;
      for(size_t k:group)if(bboxIoU(seg[id].box,seg[k].box)>.20f||
        mergeIntersection(seg[id].box,seg[k].box)>.30*std::min(mergeArea(seg[id].box),mergeArea(seg[k].box)))
        distinct=false;
      if(distinct)group.push_back(id);
    }
    bool independent=false;
    for(const auto& s:seg){
      if(s.box.class_id!=2||!validMergeBox(s.box)||s.mask.size()!=size_t(w)*h||
         bboxIoU(t,s.box)<.5f)continue;
      size_t own=0,exclusive=0;
      for(int y=y0;y<y1;y+=stride)for(int x=x0;x<x1;x+=stride){
        const size_t q=size_t(y)*w+x;
        if(s.mask[q]){
          ++own;bool base=false;
          for(size_t id:group)if(seg[id].mask[q]){base=true;break;}
          if(!base)++exclusive;
        }
      }
      if(own>=12&&exclusive>=12&&double(exclusive)>.25*own){independent=true;break;}
    }
    if(!independent)return true;
  }
  return false;
}
} // namespace nvwa

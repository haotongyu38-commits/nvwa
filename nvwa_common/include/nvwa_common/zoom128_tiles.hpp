#pragma once
#include <nvwa_common/yolo_seg_decode.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
namespace nvwa::zoom128 {
struct Tile {int x=0,y=0,w=0,h=0;};
// Six overlapping native crops. No existing detections required.
inline Tile tileFor(int w,int h,unsigned i){
  if(w<640||h<480||w>4096||h>4096)return {};
  i%=6;return {int(i%3)*(w-640)/2,int(i/3)*(h-480),640,480};
}
inline bool interiorBox(const PoseBox& b,const Tile& t){
  return t.w>0&&t.h>0&&b.class_id>=0&&b.class_id<=2&&
    std::isfinite(b.x1)&&std::isfinite(b.y1)&&std::isfinite(b.x2)&&std::isfinite(b.y2)&&
    std::isfinite(b.score)&&b.x1>=5&&b.y1>=5&&b.x2<=t.w-5&&b.y2<=t.h-5&&
    b.x2-b.x1>=8&&b.y2-b.y1>=8&&
    (b.x2-b.x1)*(b.y2-b.y1)<=.60*t.w*t.h;
}
inline PoseBox nativeBox(PoseBox b,const Tile& t){
  b.x1+=t.x;b.x2+=t.x;b.y1+=t.y;b.y2+=t.y;b.keypoints={};return b;
}
inline bool liftMask(SegInstance& s,const Tile& t,int w,int h){
  if(w<=0||h<=0||t.x<0||t.y<0||t.w<=0||t.h<=0||
     t.x+t.w>w||t.y+t.h>h||!interiorBox(s.box,t)||
     s.mask.size()!=size_t(t.w)*t.h)return false;
  size_t n=0;
  for(int y=0;y<t.h;++y)for(int x=0;x<t.w;++x)if(s.mask[size_t(y)*t.w+x]){
    if(x<3||y<3||x>=t.w-3||y>=t.h-3)return false;
    ++n;
  }
  if(n<48||n>.60*t.w*t.h)return false;
  std::vector<uint8_t> native(size_t(w)*h,0);
  for(int y=0;y<t.h;++y)std::memcpy(native.data()+size_t(y+t.y)*w+t.x,
    s.mask.data()+size_t(y)*t.w,size_t(t.w));
  s.box=nativeBox(s.box,t);s.mask=std::move(native);return true;
}
inline double area(const PoseBox& b){return std::max(0.f,b.x2-b.x1)*std::max(0.f,b.y2-b.y1);}
inline bool conflicts(const PoseBox& a,const PoseBox& b){
  const double small=std::min(area(a),area(b));
  const double inter=std::max(0.f,std::min(a.x2,b.x2)-std::max(a.x1,b.x1))*
    std::max(0.f,std::min(a.y2,b.y2)-std::max(a.y1,b.y1));
  return bboxIoU(a,b)>=.35f||(small>0&&inter/small>=.70);
}
struct SplitEvidence {
  bool valid=false;
  double parent_coverage=0.,a_inside=0.,b_inside=0.,sibling_overlap=0.;
};
inline double intersectionArea(const PoseBox& a,const PoseBox& b){
  return std::max(0.f,std::min(a.x2,b.x2)-std::max(a.x1,b.x1))*
    std::max(0.f,std::min(a.y2,b.y2)-std::max(a.y1,b.y1));
}
// Fast box prefilter only. A parent must plausibly contain two *distinct*
// children of the same BASE class. TOP stays on its original path.
inline bool splitBoxes(const PoseBox& parent,const PoseBox& a,const PoseBox& b){
  const double pa=area(parent),aa=area(a),ba=area(b);
  if(parent.class_id<0||parent.class_id>1||a.class_id!=parent.class_id||
     b.class_id!=parent.class_id||pa<=0||aa<=0||ba<=0)return false;
  if(aa<.20*pa||ba<.20*pa||aa>.72*pa||ba>.72*pa)return false;
  if(intersectionArea(parent,a)<.80*aa||intersectionArea(parent,b)<.80*ba)return false;
  return intersectionArea(a,b)<=.18*std::min(aa,ba);
}
// Native pixel evidence: do not split using just bounding boxes or nominal
// dimensions. Decoder masks are bounded by their own boxes. All masks come
// from the same acquisition. The pixel loop has a fixed area limit.
inline SplitEvidence splitMaskEvidence(const SegInstance& parent,
    const SegInstance& a,const SegInstance& b,int w,int h){
  SplitEvidence out;
  if(w<=0||h<=0||w>4096||h>4096||!splitBoxes(parent.box,a.box,b.box))return out;
  const size_t n=size_t(w)*h;
  if(parent.mask.size()!=n||a.mask.size()!=n||b.mask.size()!=n)return out;
  const auto& p=parent.box;const auto& x=a.box;const auto& y=b.box;
  const int l=int(std::floor(std::clamp(std::min({p.x1,x.x1,y.x1}),0.f,float(w))));
  const int t=int(std::floor(std::clamp(std::min({p.y1,x.y1,y.y1}),0.f,float(h))));
  const int r=int(std::ceil(std::clamp(std::max({p.x2,x.x2,y.x2}),0.f,float(w))));
  const int d=int(std::ceil(std::clamp(std::max({p.y2,x.y2,y.y2}),0.f,float(h))));
  if(r<=l||d<=t||size_t(r-l)*(d-t)>250000)return out;
  size_t np=0,na=0,nb=0,pa=0,pb=0,pu=0,ab=0;
  for(int j=t;j<d;++j)for(int i=l;i<r;++i){
    const size_t k=size_t(j)*w+i;
    const bool p=parent.mask[k]!=0,a0=a.mask[k]!=0,b0=b.mask[k]!=0;
    np+=p;na+=a0;nb+=b0;pa+=p&&a0;pb+=p&&b0;pu+=p&&(a0||b0);ab+=a0&&b0;
  }
  if(np<96||na<48||nb<48)return out;
  out.parent_coverage=double(pu)/np;out.a_inside=double(pa)/na;
  out.b_inside=double(pb)/nb;out.sibling_overlap=double(ab)/std::min(na,nb);
  out.valid=out.parent_coverage>=.72&&out.a_inside>=.75&&out.b_inside>=.75&&
    out.sibling_overlap<=.10&&na>=.20*np&&nb>=.20*np;
  return out;
}
}

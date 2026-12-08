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
}

#pragma once
#include <nvwa_common/merged_top_filter.hpp>
#include <opencv2/core.hpp>
#include <numeric>
namespace nvwa {
// Preview-only duplicate masks: same predicted class, mutual high mask
// overlap, similar box. Never remove a conflicting class as a duplicate.
inline std::vector<bool> duplicatePreviewMasks(const std::vector<SegInstance>& seg,
    const std::vector<bool>& excluded,int w,int h){
  std::vector<bool> dup(seg.size(),false);
  if(w<=0||h<=0||w>4096||h>4096||seg.size()>32)return dup;
  std::vector<size_t> order(seg.size());
  std::iota(order.begin(),order.end(),0);
  std::stable_sort(order.begin(),order.end(),[&](size_t a,size_t b){
    const float x=seg[a].box.score,y=seg[b].box.score;
    return (std::isfinite(x)?x:-1.f)>(std::isfinite(y)?y:-1.f);
  });
  for(size_t a=0;a<order.size();++a){
    const size_t i=order[a];const auto& m=seg[i];
    if(dup[i]||(i<excluded.size()&&excluded[i])||!validMergeBox(m.box)||m.mask.size()!=size_t(w)*h)continue;
    for(size_t b=a+1;b<order.size();++b){
      const size_t j=order[b];const auto& n=seg[j];
      if(dup[j]||(j<excluded.size()&&excluded[j])||m.box.class_id!=n.box.class_id||
         !validMergeBox(n.box)||n.mask.size()!=size_t(w)*h||bboxIoU(m.box,n.box)<.72f)continue;
      const int x0=int(std::clamp(std::min(m.box.x1,n.box.x1),0.f,float(w))),
        x1=int(std::clamp(std::ceil(std::max(m.box.x2,n.box.x2)),0.f,float(w))),
        y0=int(std::clamp(std::min(m.box.y1,n.box.y1),0.f,float(h))),
        y1=int(std::clamp(std::ceil(std::max(m.box.y2,n.box.y2)),0.f,float(h)));
      const int step=std::max(1,int(std::ceil(std::sqrt(double(x1-x0)*(y1-y0)/1600.))));
      size_t ma=0,mb=0,both=0;
      for(int y=y0;y<y1;y+=step)for(int x=x0;x<x1;x+=step){
        const size_t q=size_t(y)*w+x;const bool m1=m.mask[q],m2=n.mask[q];ma+=m1;mb+=m2;both+=m1&&m2;
      }
      if(ma>=32&&mb>=32&&double(both)>=.88*ma&&double(both)>=.88*mb)dup[j]=true;
    }
  }
  return dup;
}
// RGB hint for an independent network preview. 2 means two colors,
// NOT a 200 mm material classification. Pure color is not size proof.
inline int previewRegionColor(const cv::Mat& hsv,const PoseBox& box,int w,int h,
    const std::vector<uint8_t>* mask=nullptr){
  if(hsv.type()!=CV_8UC3||hsv.empty()||!validMergeBox(box)||w<=0||h<=0||
     (mask&&mask->size()!=size_t(w)*h))return -1;
  const double sx=double(hsv.cols)/w,sy=double(hsv.rows)/h;
  const int x0=int(std::clamp(std::floor(box.x1*sx),0.,double(hsv.cols))),
    x1=int(std::clamp(std::ceil(box.x2*sx),0.,double(hsv.cols))),
    y0=int(std::clamp(std::floor(box.y1*sy),0.,double(hsv.rows))),
    y1=int(std::clamp(std::ceil(box.y2*sy),0.,double(hsv.rows)));
  if(x1-x0<6||y1-y0<6)return -1;
  const int step=std::max(1,int(std::ceil(std::sqrt(double(x1-x0)*(y1-y0)/900.))));
  int n=0,r=0,b=0;
  for(int y=y0;y<y1;y+=step)for(int x=x0;x<x1;x+=step){
    if(mask){
      const int u=std::min(w-1,int(x/sx)),v=std::min(h-1,int(y/sy));
      if(!(*mask)[size_t(v)*w+u])continue;
    }
    ++n;const auto p=hsv.at<cv::Vec3b>(y,x);
    if(p[1]<65||p[2]<50)continue;
    if(p[0]<=18||p[0]>=165)++r;
    else if(p[0]>=90&&p[0]<=140)++b;
  }
  if(n<32)return -1;
  if(r>=.65*n&&b<=.10*n)return 0;
  if(b>=.65*n&&r<=.10*n)return 1;
  if(r>=.20*n&&b>=.20*n&&r+b>=.70*n)return 2;
  return -1;
}
// An unassociated TOP proposal may be a duplicate of one or several
// positively measured base masks. Test actual same-acquisition pixels,
// never bounding-box union alone. Any substantial positive top support
// prevents suppression. No raw inference or physical identity is modified.
inline bool topExplainedByBaseMasks(const PoseBox& p,const std::vector<SegInstance>& segs,
    const std::vector<size_t>& bases,const std::vector<size_t>& tops,int w,int h){
  if(p.class_id!=2||!validMergeBox(p)||w<=0||h<=0||bases.empty())return false;
  auto valid=[&](size_t i){return i<segs.size()&&segs[i].mask.size()==size_t(w)*h;};
  if(!std::all_of(bases.begin(),bases.end(),valid)||!std::all_of(tops.begin(),tops.end(),valid))return false;
  const int x0=int(std::clamp(std::floor(double(p.x1)),0.,double(w))),
    x1=int(std::clamp(std::ceil(double(p.x2)),0.,double(w))),
    y0=int(std::clamp(std::floor(double(p.y1)),0.,double(h))),
    y1=int(std::clamp(std::ceil(double(p.y2)),0.,double(h)));
  if(x1-x0<8||y1-y0<8||double(x1-x0)*(y1-y0)<.90*mergeArea(p))return false;
  const int step=std::max(1,int(std::ceil(std::sqrt(double(x1-x0)*(y1-y0)/900.))));
  int n=0,covered=0,protected_top=0;
  for(int y=y0;y<y1;y+=step)for(int x=x0;x<x1;x+=step){
    const auto k=size_t(y)*w+x;++n;
    covered+=std::any_of(bases.begin(),bases.end(),[&](size_t i){return segs[i].mask[k]!=0;});
    protected_top+=std::any_of(tops.begin(),tops.end(),[&](size_t i){return segs[i].mask[k]!=0;});
  }
  return n>=64&&covered>=.90*n&&protected_top<.05*n;
}
// Weak material-color rejection for geometry display only. Low saturation
// alone is not sufficient: require enough illuminated mask samples. No
// rejection of unassociated raw Pose or authorization of remaining tops.
inline bool previewBackgroundMask(const cv::Mat& hsv,const cv::Mat& mask){
  if(hsv.type()!=CV_8UC3||mask.type()!=CV_8UC1||hsv.size()!=mask.size())return false;
  size_t total=0,lit=0,material=0;
  for(int y=0;y<hsv.rows;y+=3)for(int x=0;x<hsv.cols;x+=3){
    if(!mask.at<uint8_t>(y,x))continue;
    ++total;const auto q=hsv.at<cv::Vec3b>(y,x);
    if(q[2]<50)continue;
    ++lit;
    if(q[1]>=55&&(q[0]<=18||q[0]>=165||(q[0]>=90&&q[0]<=140)))++material;
  }
  return total>=60&&lit>=.75*total&&material<.15*lit;
}
}

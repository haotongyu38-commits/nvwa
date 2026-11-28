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

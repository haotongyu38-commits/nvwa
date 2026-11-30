#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
namespace nvwa {
struct AdaptiveDepthSamplePlan {
  int base_stride=1,final_stride=1;
  size_t estimated_full_valid=0,predicted_final_valid=0;
  bool densified=false;
};
// Estimate full-resolution valid depth from the exact eroded mask area and
// the coarse grid's measured valid-depth ratio. The denser retry is bounded.
inline AdaptiveDepthSamplePlan adaptiveDepthSamplePlan(
    size_t roi_area,int base_stride,size_t base_valid,
    size_t eroded_mask_pixels,double valid_ratio,
    size_t target_points=640,size_t max_probe_pixels=24000){
  AdaptiveDepthSamplePlan p;
  p.base_stride=std::max(1,base_stride);p.final_stride=p.base_stride;
  if(p.base_stride<=1||target_points==0)return p;
  const int min_stride=std::max(1,int(std::ceil(std::sqrt(
    double(roi_area)/std::max<size_t>(1,max_probe_pixels)))));
  const double ratio=std::clamp(valid_ratio,0.,1.);
  p.estimated_full_valid=eroded_mask_pixels?
    size_t(std::llround(eroded_mask_pixels*ratio)):
    base_valid*size_t(p.base_stride)*size_t(p.base_stride);
  if(p.estimated_full_valid==0&&base_valid)
    p.estimated_full_valid=base_valid*size_t(p.base_stride)*size_t(p.base_stride);
  int next=p.base_stride;
  if(base_valid==0)next=std::max(min_stride,p.base_stride/2);
  else if(base_valid<target_points*3/4&&p.estimated_full_valid>0)
    next=std::max(min_stride,int(std::floor(std::sqrt(
      double(p.estimated_full_valid)/double(target_points)))));
  next=std::clamp(next,1,p.base_stride);
  if(next<p.base_stride){p.final_stride=next;p.densified=true;}
  if(p.estimated_full_valid)p.predicted_final_valid=size_t(std::llround(
    double(p.estimated_full_valid)/(double(p.final_stride)*p.final_stride)));
  return p;
}
} // namespace nvwa

#pragma once
#include <nvwa_common/measured_cuboid_edges.hpp>
#include <nvwa_common/merged_top_filter.hpp>
#include <string>
namespace nvwa {
struct PreviewSizeEvidence {
  double outline_m=0.;
  double supported_span_m=0.;
  bool rejects_top=false;
  std::string reason="NO_SIZE_CONFLICT";
};
inline PreviewSizeEvidence previewSizeEvidence(const MeasuredCuboid& m){
  PreviewSizeEvidence e;
  e.supported_span_m=m.longest_m;
  for(const auto& f:m.outlines){
    for(size_t i=0;i<4;++i){
      if(!f.side_supported[i])continue;
      const double len=(f.corners[(i+1)%4]-f.corners[i]).norm();
      if(std::isfinite(len))e.outline_m=std::max(e.outline_m,len);
    }
    // Require two opposite supported boundaries of similar length.
    // A short or cropped face never positively establishes a 200 mm object.
    for(size_t i=0;i<2;++i){
      if(!f.side_supported[i]||!f.side_supported[i+2])continue;
      const double a=(f.corners[i+1]-f.corners[i]).norm();
      const double b=(f.corners[(i+3)%4]-f.corners[i+2]).norm();
      if(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<.025)
        e.supported_span_m=std::max(e.supported_span_m,std::min(a,b));
    }
  }
  // A >260 mm supported span is direct evidence against a 200 mm top.
  // Also accept a large supported face edge when multiple independent planes
  // were fitted: this catches partially cropped 350 mm bases whose opposite
  // boundary is hidden, while avoiding a one-plane outline-only rejection.
  // Very long spans/outlines can still be merged masks or background.
  if(std::isfinite(e.supported_span_m)&&e.supported_span_m>.26&&e.supported_span_m<=.40){
    e.rejects_top=true;e.reason="SUPPORTED_SPAN_GT_260MM";return e;
  }
  if(m.plane_count>=2&&std::isfinite(e.outline_m)&&e.outline_m>.26&&e.outline_m<=.40){
    e.rejects_top=true;e.reason="MULTI_PLANE_OUTLINE_GT_260MM";return e;
  }
  return e;
}
// One unambiguous same-frame Seg support for a Pose box. No cross-frame
// matching; no forced association if nearby objects are equally plausible.
inline int previewPoseAssociation(const PoseBox& p,const std::vector<SegInstance>& seg,
    const std::vector<bool>& excluded,int w,int h){
  if(!validMergeBox(p)||w<=0||h<=0)return -1;
  auto clip=[&](PoseBox b){
    b.x1=std::clamp(b.x1,0.f,float(w));b.x2=std::clamp(b.x2,0.f,float(w));
    b.y1=std::clamp(b.y1,0.f,float(h));b.y2=std::clamp(b.y2,0.f,float(h));return b;
  };
  const auto t=clip(p);if(!validMergeBox(t))return -1;
  float best=0,second=0;int id=-1;
  for(size_t i=0;i<seg.size();++i){
    if(i<excluded.size()&&excluded[i])continue;
    if(!validMergeBox(seg[i].box)||seg[i].mask.size()!=size_t(w)*h)continue;
    const auto b=clip(seg[i].box);if(!validMergeBox(b))continue;
    const float score=bboxIoU(t,b);
    if(score>best){second=best;best=score;id=int(i);}
    else second=std::max(second,score);
  }
  return best>=.5f&&best-second>=.12f?id:-1;
}
} // namespace nvwa

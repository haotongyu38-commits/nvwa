#pragma once
#include <nvwa_common/yolo_seg_decode.hpp>
#include <cstdint>

namespace nvwa {
struct PixelAcquisition {
  std::string camera;
  int64_t stamp_ns=0;
  int width=0,height=0;
  std::string pixel_grid; // externally verified calibration/rectification identity
};
inline bool samePixels(const PixelAcquisition& a,const PixelAcquisition& b){
  return !a.camera.empty()&&!a.pixel_grid.empty()&&a.stamp_ns>0&&
    a.camera==b.camera&&a.stamp_ns==b.stamp_ns&&a.width>0&&a.height>0&&
    a.width<=4096&&a.height<=4096&&a.width==b.width&&a.height==b.height&&a.pixel_grid==b.pixel_grid;
}
struct SegAssociation {
  std::string reason;
  std::vector<std::pair<size_t,size_t>> pairs;
};
// Mapping must be provided from actual class manifest; -1 means not a single block.
// Every sufficiently overlapping competitor participates in ambiguity rejection.
inline SegAssociation associatePoseSeg(const PixelAcquisition& pframe,
    const PixelAcquisition& sframe,const std::vector<PoseBox>& poses,
    const std::vector<SegInstance>& segs,const std::vector<int>& seg_to_pose,
    float min_iou=.5f){
  if(!samePixels(pframe,sframe))return {"ACQUISITION_MISMATCH",{}};
  if(!(min_iou>0&&min_iou<=1)||poses.size()>256||segs.size()>32||seg_to_pose.empty())
    return {"INVALID_CONFIG",{}};
  auto good=[&](const PoseBox& b){return std::isfinite(b.x1)&&std::isfinite(b.y1)&&
    std::isfinite(b.x2)&&std::isfinite(b.y2)&&b.x1>=0&&b.y1>=0&&
    b.x2<=pframe.width&&b.y2<=pframe.height&&b.x2>b.x1&&b.y2>b.y1&&b.class_id>=0;};
  for(const auto& p:poses)if(!good(p))return {"INVALID_POSE_BOX",{}};
  for(const auto& s:segs){
    if(!good(s.box)||size_t(s.box.class_id)>=seg_to_pose.size()||
       s.mask.size()!=size_t(pframe.width)*pframe.height)
      return {"INVALID_SEG_INSTANCE",{}};
  }
  SegAssociation out{"NO_UNIQUE_MATCH",{}};
  std::vector<size_t> degree(segs.size(),0);
  std::vector<std::vector<size_t>> edges(poses.size());
  for(size_t i=0;i<poses.size();++i)for(size_t j=0;j<segs.size();++j){
    if(seg_to_pose[segs[j].box.class_id]<0)continue;
    if(bboxIoU(poses[i],segs[j].box)<min_iou)continue;
    if(poses[i].class_id!=seg_to_pose[segs[j].box.class_id])return {"CLASS_CONFLICT",{}};
    edges[i].push_back(j);++degree[j];
  }
  for(size_t i=0;i<edges.size();++i)if(edges[i].size()==1&&degree[edges[i][0]]==1)
    out.pairs.emplace_back(i,edges[i][0]);
  if(!out.pairs.empty())out.reason="UNIQUE_PIXEL_MATCHES";
  return out;
}
struct MaskDepth {
  std::string reason="INVALID_INPUT";
  std::vector<float> meters;
  size_t interior=0,valid=0;
};
// Erode the mask by one pixel then reject invalid/nonfinite depth.
// Do not median-reject different visible cube faces; geometric residual rejection
// and independent unmasked occlusion evidence remain mandatory downstream.
inline MaskDepth selectMaskDepth(const PixelAcquisition& mask_frame,
    const PixelAcquisition& depth_frame,const std::vector<uint8_t>& mask,
    const std::vector<float>& depth,float min_z=.1f,float max_z=5.f,
    float min_coverage=.7f,size_t min_samples=30){
  if(!samePixels(mask_frame,depth_frame)||!(min_z>0&&max_z>min_z)||
     !std::isfinite(max_z)||!(min_coverage>0&&min_coverage<=1)||min_samples==0)
    return {};
  const size_t w=mask_frame.width,h=mask_frame.height,n=w*h;
  if(mask.size()!=n||depth.size()!=n||!std::all_of(mask.begin(),mask.end(),[](uint8_t x){return x<=1;}))
    return {};
  MaskDepth out;out.meters.assign(n,std::numeric_limits<float>::quiet_NaN());
  for(size_t y=1;y+1<h;++y)for(size_t x=1;x+1<w;++x){
    const size_t i=y*w+x;
    bool inside=true;
    for(size_t yy=y-1;yy<=y+1;++yy)for(size_t xx=x-1;xx<=x+1;++xx)
      if(!mask[yy*w+xx])inside=false;
    if(!inside)continue;
    ++out.interior;
    if(std::isfinite(depth[i])&&depth[i]>=min_z&&depth[i]<=max_z){
      out.meters[i]=depth[i];++out.valid;
    }
  }
  if(out.valid<min_samples||!out.interior||double(out.valid)/out.interior<min_coverage){
    out.reason="INSUFFICIENT_MASK_DEPTH";out.meters.clear();return out;
  }
  out.reason="MASK_DEPTH_CANDIDATE";return out;
}
} // namespace nvwa

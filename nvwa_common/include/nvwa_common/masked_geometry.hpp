#pragma once
#include <nvwa_common/pose_seg_association.hpp>
#include <nvwa_common/face_corner_fit.hpp>

namespace nvwa {
struct MaskedGeometryEvidence {
  std::string reason="INVALID_INPUT";
  size_t mask_interior=0,mask_depth_valid=0;
  SurfaceEvidence raw_surface;
  FaceCornerFit fitted;
};
// Recheck a diagnostic Pose seed. A mask must never hide contrary raw depth.
// The resulting planes/corners are independent geometric observations, not
// a new pose, color-axis verification, or authorization to place/grasp.
inline MaskedGeometryEvidence recheckMaskedGeometry(const PixelAcquisition& mask_frame,
    const PixelAcquisition& depth_frame,const std::vector<uint8_t>& mask,
    const DepthFrame& raw,const CameraIntrinsics& K,
    const Eigen::Isometry3d& seed,double edge){
  MaskedGeometryEvidence out;
  if(!samePixels(mask_frame,depth_frame)||!raw.valid()||
     raw.width!=size_t(depth_frame.width)||raw.height!=size_t(depth_frame.height)||
     !K.valid()||!seed.matrix().allFinite()||!validFaceRotation(seed.linear())||
     !std::isfinite(edge)||edge<=0)return out;
  out.raw_surface=checkDepthSurface(raw,K,seed,edge);
  if(!out.raw_surface.supported){out.reason="RAW_SURFACE_UNSUPPORTED";return out;}
  auto selected=selectMaskDepth(mask_frame,depth_frame,mask,raw.meters);
  out.mask_interior=selected.interior;out.mask_depth_valid=selected.valid;
  if(selected.reason!="MASK_DEPTH_CANDIDATE"){out.reason=selected.reason;return out;}
  DepthFrame masked;masked.width=raw.width;masked.height=raw.height;
  masked.meters=std::move(selected.meters);
  out.fitted=fitVisibleCuboidCorners(masked,K,seed,edge);
  if(std::none_of(out.fitted.corners.begin(),out.fitted.corners.end(),[](const auto& c){return c.has_value();})){
    out.reason="NO_OBSERVED_THREE_PLANE_CORNER";return out;
  }
  out.reason="MASKED_CORNER_CANDIDATE";
  return out;
}
} // namespace nvwa

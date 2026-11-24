#pragma once
#include <nvwa_common/depth_surface.hpp>
#include <nvwa_common/top_orientation.hpp>
#include <string>
namespace nvwa {
struct PoseHypothesis {
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
  double reprojection_px=INFINITY;
  SurfaceEvidence surface;
};
struct PoseChoice {
  std::optional<size_t> index;
  std::string reason="NO_VALID_PNP";
};
inline bool equivalentCubeGeometry(const Eigen::Isometry3d& a,const Eigen::Isometry3d& b,double edge,double tol=.005){
  if(!a.matrix().allFinite()||!b.matrix().allFinite()||!validFaceRotation(a.linear())||
     !validFaceRotation(b.linear())||!std::isfinite(edge)||edge<=0||
     !std::isfinite(tol)||tol<=0||tol>=edge*.25)return false;
  const auto cad=cuboidCorners(edge);
  // Bijective corner match; signed-axis relabeling of a cube is not a new physical pose.
  uint8_t used=0;
  for(const auto& p:cad){
    int best=-1;double distance=INFINITY;
    for(int j=0;j<8;++j)if(!(used&(1u<<j))){
      const double d=(a*p-b*cad[j]).norm();
      if(d<distance){distance=d;best=j;}
    }
    if(best<0||distance>tol)return false;
    used|=uint8_t(1u<<best);
  }
  return used==255;
}
inline bool eligiblePoseHypothesis(const PoseHypothesis& h,double edge,double max_px){
  if(!std::isfinite(edge)||edge<=0||!std::isfinite(max_px)||max_px<=0||
     !h.pose.matrix().allFinite()||!validFaceRotation(h.pose.linear())||
     !std::isfinite(h.reprojection_px)||h.reprojection_px<0||h.reprojection_px>max_px)return false;
  for(const auto& p:cuboidCorners(edge))if(!(h.pose*p).allFinite()||(h.pose*p).z()<=.05)return false;
  return true;
}
inline PoseChoice choosePoseHypothesis(const std::vector<PoseHypothesis>& candidates,double edge,double max_px){
  PoseChoice out;
  if(!std::isfinite(edge)||edge<=0||!std::isfinite(max_px)||max_px<=0||candidates.size()>16)return out;
  std::vector<size_t> eligible;
  for(size_t i=0;i<candidates.size();++i){
    const auto& h=candidates[i];
    if(eligiblePoseHypothesis(h,edge,max_px))eligible.push_back(i);
  }
  if(eligible.empty())return out;
  // Prefer a supported model; otherwise retain the best reprojection candidate
  // ONLY when every remaining candidate describes the same physical geometry.
  auto better=[&](size_t i,size_t j){
    const auto& a=candidates[i];const auto& b=candidates[j];
    if(a.surface.supported!=b.surface.supported)return a.surface.supported;
    return a.reprojection_px<b.reprojection_px;
  };
  size_t best=eligible.front();
  for(auto i:eligible)if(better(i,best))best=i;
  const auto& selected=candidates[best];
  for(auto i:eligible){
    if(i==best||equivalentCubeGeometry(selected.pose,candidates[i].pose,edge))continue;
    const auto& s=candidates[i].surface;
    // Missing/clipped depth is NOT contradictory evidence. Only enough actual
    // first-surface disagreement may eliminate a physically different pose.
    const bool contradicted=s.evaluated&&!s.supported&&s.expected>=30&&
        s.behind+s.occluded>=.2*s.expected;
    if(!selected.surface.supported||!contradicted){out.reason="AMBIGUOUS_PHYSICAL_PNP";return out;}
  }
  out.index=best;out.reason=selected.surface.supported?"DEPTH_SUPPORTED_PNP":"UNIQUE_GEOMETRY_PNP";
  return out;
}
struct PoseHypothesisDiagnostics {
  size_t eligible=0,duplicate_label_pairs=0,symmetry_relabel_pairs=0,distinct_geometry_pairs=0;
  double max_equivalent_rotation_deg=0;
};
// Diagnostic only: classify eligible generated pairs without changing the
// pose decision. An unobserved symmetry is not evidence of semantic uniqueness.
inline PoseHypothesisDiagnostics describePoseHypotheses(
    const std::vector<PoseHypothesis>& candidates,double edge,double max_px){
  PoseHypothesisDiagnostics d;
  if(candidates.size()>16)return d;
  std::vector<size_t> eligible;
  for(size_t i=0;i<candidates.size();++i)
    if(eligiblePoseHypothesis(candidates[i],edge,max_px))eligible.push_back(i);
  d.eligible=eligible.size();
  for(size_t i=0;i<eligible.size();++i)for(size_t j=i+1;j<eligible.size();++j){
    const auto& a=candidates[eligible[i]].pose;const auto& b=candidates[eligible[j]].pose;
    if(!equivalentCubeGeometry(a,b,edge)){++d.distinct_geometry_pairs;continue;}
    const Eigen::Matrix3d R=a.linear().transpose()*b.linear();
    const double angle=std::acos(std::clamp((R.trace()-1.)*.5,-1.,1.))*180./3.141592653589793;
    d.max_equivalent_rotation_deg=std::max(d.max_equivalent_rotation_deg,angle);
    // The minimum nontrivial proper cube relabeling is 90 degrees.
    if(angle>45.)++d.symmetry_relabel_pairs;else ++d.duplicate_label_pairs;
  }
  return d;
}
}

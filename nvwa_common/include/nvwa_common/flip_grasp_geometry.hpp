#pragma once
#include <nvwa_common/top_orientation.hpp>
#include <algorithm>
#include <cmath>
#include <vector>
namespace nvwa {
struct ClearanceBox {
  Eigen::Vector3d min=Eigen::Vector3d::Zero(),max=Eigen::Vector3d::Zero();
  bool valid()const{return min.allFinite()&&max.allFinite()&&(max.array()>min.array()).all();}
};
struct FlipGraspConfig {
  double edge_m=.2;
  double min_jaw_opening_m=0,max_jaw_opening_m=0;
  double jaw_approach_margin_m=0;
  // Calibrated radius containing object AND tool rotating about cube center.
  double rotating_envelope_radius_m=0;
  double clearance_m=0,max_lift_m=0;
  double support_z_m=0;
  ClearanceBox workspace;
  std::vector<ClearanceBox> obstacles;
  bool measured_config=false;
};
struct FlipGraspResult {
  bool feasible=false;
  std::string reason="UNVERIFIED_CONFIGURATION";
  Eigen::Vector3d center_map=Eigen::Vector3d::Zero();
  Eigen::Vector3d jaw_axis_map=Eigen::Vector3d::Zero();
  Eigen::Vector3d contact_a_map=Eigen::Vector3d::Zero(),contact_b_map=Eigen::Vector3d::Zero();
  Eigen::Vector3d rotation_center_map=Eigen::Vector3d::Zero();
  double jaw_opening_m=0,required_lift_m=0;
};
// Conservative screening for a parallel-jaw tool rotating about its closing axis.
// Tests centered contacts and an enclosing sphere at the elevated rotation center.
// Does NOT check approach/lift trajectory, real IK, joint limits or force closure.
inline FlipGraspResult screenFlipGrasp(const Eigen::Isometry3d& object,
    const FlipCandidate& flip,const FlipGraspConfig& c){
  FlipGraspResult out;
  if(!c.measured_config)return out;
  auto positive=[](double x){return std::isfinite(x)&&x>0;};
  auto nonnegative=[](double x){return std::isfinite(x)&&x>=0;};
  if(!positive(c.edge_m)||!nonnegative(c.min_jaw_opening_m)||
     !positive(c.max_jaw_opening_m)||c.max_jaw_opening_m<c.min_jaw_opening_m||
     !nonnegative(c.jaw_approach_margin_m)||!positive(c.rotating_envelope_radius_m)||
     !positive(c.clearance_m)||!positive(c.max_lift_m)||!std::isfinite(c.support_z_m)||
     !c.workspace.valid()||c.rotating_envelope_radius_m<std::sqrt(3.)*c.edge_m/2){
    out.reason="INVALID_CALIBRATION";return out;
  }
  for(const auto& b:c.obstacles)if(!b.valid()){out.reason="INVALID_OBSTACLE";return out;}
  if(!object.matrix().allFinite()||!validFaceRotation(object.linear())||
     !std::isfinite(flip.angle_rad)||flip.angle_rad<=1e-7||
     flip.angle_rad>3.141592653589793+1e-8||!flip.axis_map.allFinite()||
     std::abs(flip.axis_map.norm()-1)>1e-6){
    out.reason="INVALID_OR_NOOP_FLIP";return out;
  }
  const auto R=object.linear();
  out.center_map=object*Eigen::Vector3d(0,0,c.edge_m/2);
  if(!upwardFace(R)||std::abs(flip.axis_map.z())>.087155743){
    out.reason="NON_HORIZONTAL_AXIS_OR_OBJECT";return out;
  }
  double best=0;
  for(int i=0;i<3;++i){
    const Eigen::Vector3d n=R.col(i);
    const double score=std::abs(n.dot(flip.axis_map));
    if(score>best){best=score;out.jaw_axis_map=n;}
  }
  // Require a real opposing face pair, not a diagonal or corner pinch.
  if(best<.996194698||std::abs(out.jaw_axis_map.z())>.087155743){
    out.reason="NO_OPPOSING_SIDE_FACE_PAIR";return out;
  }
  if(out.jaw_axis_map.dot(flip.axis_map)<0)out.jaw_axis_map=-out.jaw_axis_map;
  out.jaw_opening_m=c.edge_m;
  if(c.min_jaw_opening_m>c.edge_m||c.max_jaw_opening_m<c.edge_m+2*c.jaw_approach_margin_m){
    out.reason="JAW_RANGE_INSUFFICIENT";return out;
  }
  out.contact_a_map=out.center_map+out.jaw_axis_map*c.edge_m/2;
  out.contact_b_map=out.center_map-out.jaw_axis_map*c.edge_m/2;
  double bottom=INFINITY;
  for(const auto& p:cuboidCorners(c.edge_m))bottom=std::min(bottom,(object*p).z());
  if(std::abs(bottom-c.support_z_m)>.025){out.reason="SUPPORT_HEIGHT_MISMATCH";return out;}
  const double radius=c.rotating_envelope_radius_m+c.clearance_m;
  out.required_lift_m=std::max(0.,c.support_z_m+radius-out.center_map.z());
  if(out.required_lift_m>c.max_lift_m){out.reason="LIFT_LIMIT";return out;}
  out.rotation_center_map=out.center_map+Eigen::Vector3d(0,0,out.required_lift_m);
  const auto extent=Eigen::Vector3d::Constant(radius);
  if(((out.rotation_center_map-extent).array()<c.workspace.min.array()).any()||
     ((out.rotation_center_map+extent).array()>c.workspace.max.array()).any()){
    out.reason="ROTATION_OUTSIDE_WORKSPACE";return out;
  }
  for(const auto& b:c.obstacles){
    const Eigen::Vector3d nearest=out.rotation_center_map.cwiseMax(b.min).cwiseMin(b.max);
    if((nearest-out.rotation_center_map).norm()<=radius){
      out.reason="ROTATING_ENVELOPE_INTERSECTS_OBSTACLE";return out;
    }
  }
  out.feasible=true;out.reason="STATIC_ROTATION_ENVELOPE_ONLY";return out;
}
}

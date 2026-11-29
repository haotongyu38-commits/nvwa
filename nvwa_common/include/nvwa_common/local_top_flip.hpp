#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace nvwa {
struct LocalFlipOption {
  Eigen::Vector3d axis=Eigen::Vector3d::Zero();
  double degrees=0, residual_deg=0, alignment=0;
  // Direction of initial motion of the current upper face about the cube center.
  Eigen::Vector3d upper_motion=Eigen::Vector3d::Zero();
};
struct LocalTopFlip {
  std::string action="UNKNOWN",reason="NO_COLOR_AXIS";
  std::vector<LocalFlipOption> options;
};
inline double flipAngle(const Eigen::Vector3d& a,const Eigen::Vector3d& b){
  return std::acos(std::clamp(a.dot(b),-1.,1.))*180./3.141592653589793;
}
// Inputs all in the same right-handed frame. red is signed toward the RED
// pure face, up is the local vertical, preferred is a *heuristic* grasp axis.
// No IK, collision, measured gravity, or execution authorization implied.
// Direction label uses REP103 base axes only. Preserve diagonal directions.
inline std::string flipHorizontalDirection(const Eigen::Vector3d& v){
  if(!v.allFinite()||std::hypot(v.x(),v.y())<1e-6)return "NONE";
  const double a=std::atan2(v.y(),v.x())*180./3.141592653589793;
  const int i=(int(std::floor((a+22.5)/45.))+8)%8;
  static const char* names[]={"FORWARD","FRONT_LEFT","LEFT","REAR_LEFT","BACK","REAR_RIGHT","RIGHT","FRONT_RIGHT"};
  return names[i];
}
inline LocalTopFlip localTopFlip(const Eigen::Vector3d& red,const Eigen::Vector3d& up,
    bool target_red,int observed,const Eigen::Matrix3d* cube_axes,
    const Eigen::Vector3d& preferred){
  LocalTopFlip out;
  if(!red.allFinite()||!up.allFinite()||red.norm()<.9||up.norm()<.9||
     observed<0||observed>2)return out;
  const auto u=up.normalized();
  const Eigen::Vector3d n=(target_red?1.:-1.)*red.normalized();
  const double angle=flipAngle(n,u);
  const int measured=angle<=15?0:angle>=165?2:std::abs(angle-90)<=15?1:-1;
  const int expected=observed==1?1:((observed==0)==target_red?0:2);
  if(measured!=expected){out.reason="COLOR_AXIS_CONFLICT";return out;}
  if(expected==0){if(angle>5.){out.reason="TILT_RECHECK";return out;}out.action="KEEP";out.reason="TARGET_COLOR_UP";out.options.push_back({Eigen::Vector3d::Zero(),0,angle,0});return out;}
  // Do not recommend a physically tilted/unsupported cube as a flat 90/180 job.
  if(std::abs(angle-(expected==1?90.:180.))>5.){
    out.reason="TILT_RECHECK";return out;
  }
  if(expected==1){
    const Eigen::Vector3d axis=n.cross(u).normalized();
    const double residual=flipAngle(Eigen::AngleAxisd(angle*3.141592653589793/180.,axis)*n,u);
    out.options.push_back({axis,angle,residual,0,axis.cross(u)});
    out.action="QUARTER_TURN";out.reason="SHORTEST_COLOR_AXIS";return out;
  }
  if(!cube_axes||!cube_axes->allFinite()||
     !(cube_axes->transpose()*(*cube_axes)).isApprox(Eigen::Matrix3d::Identity(),1e-5)||
     std::abs(std::abs(cube_axes->determinant())-1.)>1e-5){
    out.reason="NO_MEASURED_SIDE_AXES";return out;
  }
  // A half-turn has two equivalent opposing-face grasp axes. Retain both
  // signed directions, since real joint travel and collisions can differ.
  for(int k=0;k<3;++k){
    const Eigen::Vector3d a=cube_axes->col(k);
    if(std::abs(a.dot(u))>std::sin(5.*3.141592653589793/180.)||
       std::abs(a.dot(n))>std::sin(5.*3.141592653589793/180.))continue;
    const double residual=flipAngle(Eigen::AngleAxisd(3.141592653589793,a)*n,u);
    if(residual>5.)continue;
    for(double sign:{1.,-1.}){
      Eigen::Vector3d axis=sign*a;
      double score=preferred.allFinite()&&preferred.norm()>.9?std::abs(axis.dot(preferred.normalized())):0.;
      out.options.push_back({axis,180.,residual,score,axis.cross(u)});
    }
  }
  if(out.options.empty()){out.reason="NO_SUPPORTED_HALF_TURN_AXIS";return out;}
  std::sort(out.options.begin(),out.options.end(),[](const auto& a,const auto& b){
    const auto ar=std::lround(a.alignment*1000000.),br=std::lround(b.alignment*1000000.);
    if(ar!=br)return ar>br;
    const auto ae=std::lround(a.residual_deg*1000000.),be=std::lround(b.residual_deg*1000000.);
    if(ae!=be)return ae<be;
    // canonical signed ordering, independent of cuboid axis sign/permutation.
    for(int k=0;k<3;++k){const auto av=std::lround(a.axis[k]*1000000.),bv=std::lround(b.axis[k]*1000000.);if(av!=bv)return av>bv;}
    return false;
  });
  out.action="HALF_TURN";out.reason="GEOMETRIC_AXIS_RANK_ONLY";return out;
}
} // namespace nvwa

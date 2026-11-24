#pragma once
#include <nvwa_common/geometry.hpp>
#include <Eigen/Geometry>
#include <array>
#include <algorithm>
#include <optional>
#include <vector>
#include <string>
namespace nvwa {
struct CuboidFace {
  std::array<int,4> corners;
  Eigen::Vector3d normal;
};
inline std::array<CuboidFace,6> cuboidFaces(){
  return {{{{1,2,6,5},Eigen::Vector3d::UnitX()},
           {{0,4,7,3},-Eigen::Vector3d::UnitX()},
           {{3,7,6,2},Eigen::Vector3d::UnitY()},
           {{0,1,5,4},-Eigen::Vector3d::UnitY()},
           {{4,5,6,7},Eigen::Vector3d::UnitZ()},
           {{0,3,2,1},-Eigen::Vector3d::UnitZ()}}};
}
inline bool validFaceRotation(const Eigen::Matrix3d& R){
  return R.allFinite()&&(R.transpose()*R).isApprox(Eigen::Matrix3d::Identity(),1e-6)
    &&std::abs(R.determinant()-1)<1e-6;
}
inline double faceVisibilityCos(const Eigen::Isometry3d& camera_object,int face,double edge){
  if(face<0||face>=6||!camera_object.matrix().allFinite()||
     !validFaceRotation(camera_object.linear())||!std::isfinite(edge)||edge<=0)return -1;
  const auto faces=cuboidFaces();const auto corners=cuboidCorners(edge);
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  for(int i:faces[face].corners){
    const Eigen::Vector3d p=camera_object*corners[i];
    if(p.z()<=.05)return -1;
    center+=p;
  }
  center/=4;
  if(center.norm()<1e-8)return -1;
  return (camera_object.linear()*faces[face].normal).dot(-center.normalized());
}
inline std::optional<int> upwardFace(const Eigen::Matrix3d& R,double min_cos=.996194698){
  if(!validFaceRotation(R)||!std::isfinite(min_cos)||min_cos<=.707107||min_cos>1)return std::nullopt;
  const auto faces=cuboidFaces();
  for(int i=0;i<6;++i)if((R*faces[i].normal).z()>=min_cos)return i;
  return std::nullopt;
}
enum class FaceColor {Unknown,Red,Blue,Mixed};
struct FaceColorObservation {
  int face=-1;
  FaceColor color=FaceColor::Unknown;
  int red_direction_face=-1; // optional physical red axis from the mixed face
};
// Perspective warp corners map to (0,0),(1,0),(1,1),(0,1).
inline std::optional<int> mixedRedDirection(int face,const std::string& orientation){
  if(face<0||face>=6)return std::nullopt;
  const auto faces=cuboidFaces();
  const auto corners=cuboidCorners(1);
  const auto& c=faces[face].corners;
  Eigen::Vector3d direction;
  if(orientation=="RED_RIGHT")direction=corners[c[1]]-corners[c[0]];
  else if(orientation=="RED_LEFT")direction=corners[c[0]]-corners[c[1]];
  else if(orientation=="RED_BOTTOM")direction=corners[c[3]]-corners[c[0]];
  else if(orientation=="RED_TOP")direction=corners[c[0]]-corners[c[3]];
  else return std::nullopt;
  for(int i=0;i<6;++i)if(direction.dot(faces[i].normal)>.99)return i;
  return std::nullopt;
}
// Enumerate physical red-face possibilities for a verified opposite-red/blue
// model with four mixed sides. Never assume the detector corner labels encode color.
inline std::vector<int> redFaceHypotheses(const std::vector<FaceColorObservation>& observed){
  std::vector<int> candidates;
  for(const auto& o:observed)if(o.face<0||o.face>=6||o.red_direction_face< -1||
     o.red_direction_face>=6||(o.red_direction_face>=0&&
     (o.color!=FaceColor::Mixed||o.red_direction_face==o.face||o.red_direction_face==(o.face^1))))return {};
  for(int red=0;red<6;++red){
    bool consistent=true;
    for(const auto& o:observed){
      const auto expected=o.face==red?FaceColor::Red:
        o.face==(red^1)?FaceColor::Blue:FaceColor::Mixed;
      if((o.color!=FaceColor::Unknown&&o.color!=expected)||
         (o.red_direction_face>=0&&o.red_direction_face!=red)){consistent=false;break;}
    }
    if(consistent)candidates.push_back(red);
  }
  return candidates;
}
inline FaceColor inferredUpColor(const Eigen::Matrix3d& R,const std::vector<int>& red_candidates){
  const auto up=upwardFace(R);if(!up||red_candidates.empty())return FaceColor::Unknown;
  FaceColor result=FaceColor::Unknown;
  for(int red:red_candidates){
    if(red<0||red>=6)return FaceColor::Unknown;
    auto c=*up==red?FaceColor::Red:*up==(red^1)?FaceColor::Blue:FaceColor::Mixed;
    if(result!=FaceColor::Unknown&&result!=c)return FaceColor::Unknown;
    result=c;
  }
  return result;
}
struct FlipCandidate {
  Eigen::Vector3d axis_map=Eigen::Vector3d::Zero();
  double angle_rad=0;
};
// Geometric candidates ONLY. No grasp, collision, joint-limit or execution guarantee.
inline std::vector<FlipCandidate> planTopFlip(const Eigen::Matrix3d& R,
    const std::vector<int>& red_candidates,FaceColor target){
  std::vector<FlipCandidate> out;
  if(!upwardFace(R)||red_candidates.size()!=1||red_candidates[0]<0||
     red_candidates[0]>=6||(target!=FaceColor::Red&&target!=FaceColor::Blue))return out;
  const int index=target==FaceColor::Red?red_candidates[0]:red_candidates[0]^1;
  const Eigen::Vector3d n=R*cuboidFaces()[index].normal;
  const Eigen::Vector3d z=Eigen::Vector3d::UnitZ();
  const double angle=std::acos(std::clamp(n.dot(z),-1.,1.));
  if(angle<1e-7){out.push_back({Eigen::Vector3d::Zero(),0});return out;}
  if(n.cross(z).norm()>1e-7){
    out.push_back({n.cross(z).normalized(),angle});return out;
  }
  for(int i=0;i<6;i+=2){
    const Eigen::Vector3d a=R*cuboidFaces()[i].normal;
    if(std::abs(a.dot(n))<1e-6)out.push_back({a,angle});
  }
  return out;
}
}

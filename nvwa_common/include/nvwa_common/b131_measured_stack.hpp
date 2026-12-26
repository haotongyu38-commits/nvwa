#pragma once
#include <nvwa_common/preview_tower_model.hpp>
#include <string_view>

namespace nvwa::b131 {
inline bool assumedStackGravity(std::string_view source){
  return source=="OPTICAL_LEVEL_ASSUMPTION"||source=="VISUAL_ODOM_INITIAL_LEVEL"||
    source=="VISUAL_ODOM_INITIAL_LEVEL_HELD";
}

inline double stackVerticalAlignment(const LocalCube& cube,const Eigen::Vector3d& up){
  return (cube.axes.transpose()*up).cwiseAbs().maxCoeff();
}

// Optical -Y is only an approximation. Require two independent rigid
// measurements to supply a *local* vertical, never a replacement IMU.
inline std::optional<Eigen::Vector3d> stackUp(const LocalCube& lo,const LocalCube& hi,
    const Eigen::Vector3d& reference_up=Eigen::Vector3d(0,-1,0)){
  if(!reference_up.allFinite()||std::abs(reference_up.squaredNorm()-1.)>1e-5)return {};
  const auto axis=[&](const LocalCube& q)->Eigen::Vector3d{
    Eigen::Index col;
    const Eigen::Vector3d alignment=q.axes.transpose()*reference_up;
    alignment.cwiseAbs().maxCoeff(&col);
    return q.axes.col(col)*(alignment[col]<0.?-1.:1.);
  };
  const auto a=axis(lo),b=axis(hi);
  if(a.dot(reference_up)<.83868||b.dot(reference_up)<.83868||a.dot(b)<.99452)return {};
  const Eigen::Vector3d up=(a+b).normalized(),delta=hi.center-lo.center;
  if(std::abs(delta.dot(up)-.35)>.045||delta.cross(up).norm()>.045)return {};
  if(!fitPreviewTowerModel({&lo,&hi,nullptr},up)||
     !measurePreviewLayerContact(lo,hi,up).within_limits)return {};
  return up;
}

// Reject competing contacts, including a normal upright pair. No greedy
// assignment by detection order and no carry-over from the last image.
inline void matchTiltedStacks(const std::vector<const LocalCube*>& cubes,
    std::vector<size_t>& mate,std::vector<Eigen::Vector3d>& axes,
    const Eigen::Vector3d& reference_up=Eigen::Vector3d(0,-1,0)){
  const size_t n=cubes.size();
  mate.assign(n,n);axes.resize(n);
  std::vector<int> degree(n);
  for(size_t i=0;i<n;++i)if(cubes[i])for(size_t j=0;j<n;++j)if(cubes[j]&&i!=j){
    const auto& a=*cubes[i];const auto& b=*cubes[j];
    if((b.center-a.center).dot(reference_up)<=0.||(a.center-b.center).norm()>.45)continue;
    if(stackVerticalAlignment(a,reference_up)>=.9659&&stackVerticalAlignment(b,reference_up)>=.9659){
      if(measurePreviewLayerContact(a,b,reference_up).within_limits){++degree[i];++degree[j];}
      continue;
    }
    if(auto up=stackUp(a,b,reference_up)){
      ++degree[i];++degree[j];mate[i]=j;mate[j]=i;axes[i]=axes[j]=*up;
    }
  }
  for(size_t i=0;i<n;++i)if(mate[i]!=n&&(degree[i]!=1||degree[mate[i]]!=1))mate[i]=n;
}
} // namespace nvwa::b131

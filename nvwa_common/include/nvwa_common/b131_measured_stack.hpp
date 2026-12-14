#pragma once
#include <nvwa_common/preview_tower_model.hpp>

namespace nvwa::b131 {
// Optical -Y is only an approximation. Require two independent rigid
// measurements to supply a *local* vertical, never a replacement IMU.
inline std::optional<Eigen::Vector3d> stackUp(const LocalCube& lo,const LocalCube& hi){
  const auto axis=[](const LocalCube& q)->Eigen::Vector3d{
    Eigen::Index col;
    q.axes.row(1).cwiseAbs().maxCoeff(&col);
    return q.axes.col(col)*(q.axes(1,col)>0.?-1.:1.);
  };
  const auto a=axis(lo),b=axis(hi);
  if(-a.y()<.83868||-b.y()<.83868||a.dot(b)<.99452)return {};
  const Eigen::Vector3d up=(a+b).normalized(),delta=hi.center-lo.center;
  if(std::abs(delta.dot(up)-.35)>.045||delta.cross(up).norm()>.045)return {};
  if(!fitPreviewTowerModel({&lo,&hi,nullptr},up)||
     !measurePreviewLayerContact(lo,hi,up).within_limits)return {};
  return up;
}

// Reject competing contacts, including a normal upright pair. No greedy
// assignment by detection order and no carry-over from the last image.
inline void matchTiltedStacks(const std::vector<const LocalCube*>& cubes,
                             std::vector<size_t>& mate,std::vector<Eigen::Vector3d>& axes){
  const size_t n=cubes.size();
  mate.assign(n,n);axes.resize(n);
  std::vector<int> degree(n);
  for(size_t i=0;i<n;++i)if(cubes[i])for(size_t j=0;j<n;++j)if(cubes[j]&&i!=j){
    const auto& a=*cubes[i];const auto& b=*cubes[j];
    if(a.center.y()<=b.center.y()||(a.center-b.center).norm()>.45)continue;
    if(a.axes.row(1).cwiseAbs().maxCoeff()>=.9659&&b.axes.row(1).cwiseAbs().maxCoeff()>=.9659){
      if(measurePreviewLayerContact(a,b).within_limits){++degree[i];++degree[j];}
      continue;
    }
    if(auto up=stackUp(a,b)){
      ++degree[i];++degree[j];mate[i]=j;mate[j]=i;axes[i]=axes[j]=*up;
    }
  }
  for(size_t i=0;i<n;++i)if(mate[i]!=n&&(degree[i]!=1||degree[mate[i]]!=1))mate[i]=n;
}
} // namespace nvwa::b131

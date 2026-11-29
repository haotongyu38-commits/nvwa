#pragma once
#include <nvwa_common/physical_preview_rules.hpp>
#include <nvwa_common/measured_cuboid_edges.hpp>
#include <nvwa_common/geometry.hpp>
#include <nvwa_common/layer_geometry.hpp>
namespace nvwa {
struct LocalCube {
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  Eigen::Matrix3d axes=Eigen::Matrix3d::Identity();
  double edge=0.,coverage=0.;
  bool inferred=false;
  std::array<Eigen::Vector3d,8> vertices()const {
    auto v=cuboidCorners(edge);
    for(auto& q:v)q=center+axes*(q-Eigen::Vector3d(0,0,edge*.5));
    return v;
  }
};
inline Eigen::Vector3d faceCenter(const FaceOutline& f){
  return (f.corners[0]+f.corners[1]+f.corners[2]+f.corners[3])*.25;
}
inline bool supportedFace(const FaceOutline& f){
  return std::count(f.side_supported.begin(),f.side_supported.end(),true)>=3&&
    std::count(f.corner_supported.begin(),f.corner_supported.end(),true)>=2;
}
// Independent CAD proposal from observed face dimensions. Validate against
// the same depth cloud; never turn a nominal vertex into a measured point.
inline std::optional<LocalCube> fitLocalCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,bool partial,
    const Eigen::Vector3d& up){
  std::optional<LocalCube> best;
  for(const auto& f:m.outlines){
    if(!supportedFace(f))continue;
    Eigen::Vector3d a=f.corners[1]-f.corners[0],b=f.corners[3]-f.corners[0];
    const double an=a.norm(),bn=b.norm();
    if(an<.045||bn<.045||std::abs(a.normalized().dot(b.normalized()))>.10)continue;
    Eigen::Vector3d x=a.normalized(),y=b.normalized(),n=x.cross(y).normalized();
    if(!n.allFinite())continue;
    Eigen::Vector3d fc=faceCenter(f);
    if(n.dot(fc)>0)n=-n;
    if(std::abs(n.dot(fc.normalized()))<.22)continue;
    bool inferred=false;
    if(!(nearSize(an,edge)&&nearSize(bn,edge))){
      if(!partial||std::abs(n.dot(up))>.30)continue;
      const bool av=std::abs(x.dot(up))>.90,bv=std::abs(y.dot(up))>.90;
      const double height=av?an:bn,width=av?bn:an;
      if(av==bv||!nearSize(width,edge)||height<.06||height>edge+.02)continue;
      const Eigen::Vector3d vertical=av?x:y;
      const Eigen::Vector3d vup=vertical.dot(up)>0?vertical:Eigen::Vector3d(-vertical);
      double hi=-INFINITY;for(const auto& pt:f.corners)hi=std::max(hi,pt.dot(vup));
      bool anchored=false;
      for(size_t k=0;k<4;++k)if(f.side_supported[k]&&
        std::abs(f.corners[k].dot(vup)-hi)<.025&&
        std::abs(f.corners[(k+1)%4].dot(vup)-hi)<.025)anchored=true;
      if(!anchored)continue;
      fc-=vup*((edge-height)*.5);inferred=true;
    }
    LocalCube q;q.edge=edge;q.inferred=inferred;
    q.center=fc-n*(edge*.5);
    q.axes.col(0)=x;q.axes.col(1)=y;q.axes.col(2)=x.cross(y).normalized();
    size_t good=0;
    for(const auto& pt:cloud){
      const Eigen::Vector3d d=(q.axes.transpose()*(pt-q.center)).cwiseAbs();
      if(d.maxCoeff()<=edge*.5+.025&&std::abs(d.maxCoeff()-edge*.5)<=.018)++good;
    }
    if(cloud.size()<80)continue;
    q.coverage=double(good)/cloud.size();
    if(q.coverage<.78)continue;
    if(best&&(q.center-best->center).norm()>.055)return std::nullopt;
    if(!best||q.coverage>best->coverage)best=q;
  }
  return best;
}
// Repository contact metric, in a level-assumed optical coordinate frame.
inline Eigen::Isometry3d localCubeBottomPose(const LocalCube& q){
  Eigen::Matrix3d level;level<<1,0,0,0,0,1,0,-1,0;
  const Eigen::Matrix3d a=level*q.axes;
  int k=0;for(int j=1;j<3;++j)if(std::abs(a(2,j))>std::abs(a(2,k)))k=j;
  Eigen::Vector3d z=a.col(k);if(z.z()<0)z=-z;
  Eigen::Vector3d x=a.col((k+1)%3);
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
  pose.linear().col(0)=x;pose.linear().col(1)=z.cross(x).normalized();pose.linear().col(2)=z;
  pose.translation()=level*q.center-z*q.edge*.5;
  return pose;
}
inline bool physicalLayerContact(const LocalCube& lower,const LocalCube& upper){
  const auto contact=measureLayerContact(localCubeBottomPose(lower),lower.edge,
    localCubeBottomPose(upper),upper.edge,.2618,.045,.65);
  return contact&&contact->within_limits;
}
} // namespace nvwa

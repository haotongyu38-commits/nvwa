#pragma once
#include <nvwa_common/rgbd.hpp>
#include <nvwa_common/geometry.hpp>
#include <Eigen/Geometry>
#include <array>
#include <limits>
namespace nvwa {
struct SurfaceCounts {
  size_t expected=0,matched=0,occluded=0,missing=0,behind=0;
  double coverage=0,occlusion=0,rmse_m=0;
  bool evaluated=false;
  bool supported=false;
};
struct SurfaceEvidence : SurfaceCounts {
  std::array<SurfaceCounts,6> faces{};
};
struct CuboidRayHit { double depth; int face; };
// Ray-box intersection: ray parameter is optical Z, not Euclidean range.
inline std::optional<CuboidRayHit> predictedCuboidHit(const Eigen::Vector3d& origin,
    const Eigen::Vector3d& ray,double edge){
  if(!origin.allFinite()||!ray.allFinite()||!std::isfinite(edge)||edge<=0)
    return std::nullopt;
  const Eigen::Vector3d lo(-edge/2,-edge/2,0),hi(edge/2,edge/2,edge);
  double enter=0,exit=std::numeric_limits<double>::infinity();
  int face=-1;
  for(int i=0;i<3;++i){
    if(std::abs(ray[i])<1e-12){
      if(origin[i]<lo[i]||origin[i]>hi[i])return std::nullopt;
      continue;
    }
    double a=(lo[i]-origin[i])/ray[i],b=(hi[i]-origin[i])/ray[i];
    int near_face=2*i+1;
    if(a>b){std::swap(a,b);near_face=2*i;}
    if(a>enter){enter=a;face=near_face;}
    exit=std::min(exit,b);
    if(exit<enter)return std::nullopt;
  }
  if(!std::isfinite(enter)||enter<=0||face<0)return std::nullopt;
  return CuboidRayHit{enter,face};
}
inline std::optional<double> predictedCuboidDepth(const Eigen::Vector3d& origin,
    const Eigen::Vector3d& ray,double edge){
  const auto hit=predictedCuboidHit(origin,ray,edge);
  if(!hit)return std::nullopt;
  return hit->depth;
}
inline void finalizeSurface(SurfaceCounts& r,double sq){
  if(r.expected<30)return;
  r.evaluated=true;
  r.coverage=double(r.matched)/r.expected;
  r.occlusion=double(r.occluded)/r.expected;
  if(r.matched)r.rmse_m=std::sqrt(sq/r.matched);
  r.supported=r.coverage>=.8&&r.occlusion<=.05&&r.matched>=30;
}
// Compare actual aligned depth against the nearest predicted visible model surface.
// Does not certify semantic identity, hidden faces or complete tower visibility.
inline SurfaceEvidence checkDepthSurface(const DepthFrame& depth,const CameraIntrinsics& K,
    const Eigen::Isometry3d& camera_object,double edge,double tolerance=.02,int stride=3){
  SurfaceEvidence r;
  const auto R=camera_object.linear();
  if(!depth.valid()||!K.valid()||!std::isfinite(K.fx)||!std::isfinite(K.fy)||
     !std::isfinite(K.cx)||!std::isfinite(K.cy)||!camera_object.matrix().allFinite()||
     !(R.transpose()*R).isApprox(Eigen::Matrix3d::Identity(),1e-6)||
     std::abs(R.determinant()-1)>1e-6||!std::isfinite(edge)||edge<=0||
     !std::isfinite(tolerance)||tolerance<=0||stride<1)return r;
  double x0=INFINITY,y0=INFINITY,x1=-INFINITY,y1=-INFINITY;
  for(const auto& corner:cuboidCorners(edge)){
    const Eigen::Vector3d p=camera_object*corner;
    if(p.z()<=.05||!p.allFinite())return r;
    const double u=K.fx*p.x()/p.z()+K.cx,v=K.fy*p.y()/p.z()+K.cy;
    if(!std::isfinite(u)||!std::isfinite(v))return r;
    x0=std::min(x0,u);x1=std::max(x1,u);y0=std::min(y0,v);y1=std::max(y1,v);
  }
  // Clipped silhouettes cannot be classified as adequately observed.
  if(x0<0||y0<0||x1>=double(depth.width)||y1>=double(depth.height))return r;
  const double area=(x1-x0+1)*(y1-y0+1);
  stride=std::max(stride,int(std::ceil(std::sqrt(area/10000.))));
  const Eigen::Vector3d origin=-R.transpose()*camera_object.translation();
  double sq=0;std::array<double,6> face_sq{};
  for(size_t y=size_t(std::ceil(y0));y<=size_t(std::floor(y1));y+=size_t(stride))
    for(size_t x=size_t(std::ceil(x0));x<=size_t(std::floor(x1));x+=size_t(stride)){
      const Eigen::Vector3d ray=R.transpose()*Eigen::Vector3d((double(x)-K.cx)/K.fx,(double(y)-K.cy)/K.fy,1);
      const auto hit=predictedCuboidHit(origin,ray,edge);
      if(!hit)continue;
      auto& face=r.faces[hit->face];
      ++r.expected;++face.expected;
      const double d=depth.meters[y*depth.width+x];
      if(!std::isfinite(d)||d<=0){++r.missing;++face.missing;continue;}
      const double error=d-hit->depth;
      if(std::abs(error)<=tolerance){++r.matched;++face.matched;sq+=error*error;face_sq[hit->face]+=error*error;}
      else if(error<0){++r.occluded;++face.occluded;}
      else {++r.behind;++face.behind;}
    }
  finalizeSurface(r,sq);
  for(int i=0;i<6;++i)finalizeSurface(r.faces[i],face_sq[i]);
  return r;
}
}

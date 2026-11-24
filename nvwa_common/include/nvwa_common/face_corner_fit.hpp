#pragma once
#include <nvwa_common/depth_surface.hpp>
#include <nvwa_common/plane_geometry.hpp>
#include <nvwa_common/top_orientation.hpp>
namespace nvwa {
struct FaceCornerFit {
  std::array<std::optional<PlaneFit>,6> planes{};
  std::array<std::optional<Eigen::Vector3d>,8> corners{};
  std::array<size_t,6> expected{};
};
// PnP defines a search region, not a measured plane. Every accepted plane is
// independently fitted to real aligned depth; never synthesize a hidden face.
inline FaceCornerFit fitVisibleCuboidCorners(const DepthFrame& depth,
    const CameraIntrinsics& K,const Eigen::Isometry3d& pose,double edge,
    double search_m=.065,double plane_tol_m=.007,int stride=2) {
  FaceCornerFit out;
  if(!depth.valid()||!K.valid()||!std::isfinite(K.fx)||!std::isfinite(K.fy)||
     !pose.matrix().allFinite()||!validFaceRotation(pose.linear())||
     !std::isfinite(edge)||edge<=0||!std::isfinite(search_m)||search_m<=0||
     !std::isfinite(plane_tol_m)||plane_tol_m<=0||stride<1)return out;
  const auto cad=cuboidCorners(edge);const auto faces=cuboidFaces();
  double x0=INFINITY,y0=INFINITY,x1=-INFINITY,y1=-INFINITY;
  for(const auto& c:cad){
    const Eigen::Vector3d p=pose*c;
    if(!p.allFinite()||p.z()<=.05)return out;
    const double x=K.fx*p.x()/p.z()+K.cx,y=K.fy*p.y()/p.z()+K.cy;
    x0=std::min(x0,x);x1=std::max(x1,x);y0=std::min(y0,y);y1=std::max(y1,y);
  }
  if(x0<0||y0<0||x1>=double(depth.width)||y1>=double(depth.height))return out;
  // Bound work even when a very close object fills the image.
  const double area=(x1-x0+1)*(y1-y0+1);
  stride=std::max(stride,int(std::ceil(std::sqrt(area/10000.))));
  const Eigen::Matrix3d Rt=pose.linear().transpose();
  const Eigen::Vector3d origin=-Rt*pose.translation();
  std::array<std::vector<Eigen::Vector3d>,6> samples;
  std::array<bool,6> visible{};
  for(int i=0;i<6;++i)visible[i]=faceVisibilityCos(pose,i,edge)>=.15;
  for(int y=int(std::ceil(y0));y<=int(std::floor(y1));y+=stride)
    for(int x=int(std::ceil(x0));x<=int(std::floor(x1));x+=stride){
      const Eigen::Vector3d ray((x-K.cx)/K.fx,(y-K.cy)/K.fy,1);
      const auto hit=predictedCuboidHit(origin,Rt*ray,edge);
      if(!hit||!visible[hit->face])continue;
      const Eigen::Vector3d local=origin+Rt*ray*hit->depth;
      // Ignore mixed depth pixels near projected edges; retain interior support.
      const Eigen::Vector3d centered=local-Eigen::Vector3d(0,0,edge/2);
      bool interior=true;
      for(int a=0;a<3;++a)if(a!=hit->face/2&&std::abs(centered[a])>edge*.46)interior=false;
      if(!interior)continue;
      ++out.expected[hit->face];
      const double d=depth.meters[size_t(y)*depth.width+size_t(x)];
      if(!std::isfinite(d)||d<=.05||std::abs(d-hit->depth)>search_m)continue;
      samples[hit->face].push_back(ray*d);
    }
  for(int i=0;i<6;++i){
    const auto& pts=samples[i];
    if(out.expected[i]<50||pts.size()<50||double(pts.size())/out.expected[i]<.7)continue;
    auto fit=ransacPlane(pts,plane_tol_m,50,150,42+i);
    if(!fit||!fit->normal.allFinite()||!std::isfinite(fit->rmse)||fit->rmse>plane_tol_m||
       double(fit->inliers.size())/out.expected[i]<.65)continue;
    const Eigen::Vector3d n=pose.linear()*faces[i].normal;
    if(fit->normal.dot(n)<0){fit->normal=-fit->normal;fit->offset=-fit->offset;}
    if(fit->normal.dot(n)<.965925826)continue; // <=15 degrees from PnP face
    out.planes[i]=std::move(fit);
  }
  for(int k=0;k<8;++k){
    std::array<int,3> ids{};int count=0;
    for(int i=0;i<6;++i)if(std::find(faces[i].corners.begin(),faces[i].corners.end(),k)!=faces[i].corners.end())ids[count++]=i;
    if(count!=3||!out.planes[ids[0]]||!out.planes[ids[1]]||!out.planes[ids[2]])continue;
    std::array<Plane,3> eq;
    bool orthogonal=true;
    for(int a=0;a<3;++a){
      const auto& p=*out.planes[ids[a]];eq[a]<<p.normal,p.offset;
      for(int b=0;b<a;++b)if(std::abs(p.normal.dot(out.planes[ids[b]]->normal))>.173648178)orthogonal=false;
    }
    if(!orthogonal)continue;
    const auto corner=intersectThreePlanes(eq,.5);
    if(!corner||!corner->allFinite()||corner->z()<=.05||(*corner-pose*cad[k]).norm()>search_m)continue;
    // Require real inliers near the corner on EACH face; not an extrapolated intersection.
    bool supported=true;
    for(int i:ids){
      size_t nearby=0;
      for(size_t j:out.planes[i]->inliers)if((samples[i][j]-*corner).norm()<edge*.25)++nearby;
      if(nearby<3)supported=false;
    }
    if(supported)out.corners[k]=*corner;
  }
  return out;
}
}

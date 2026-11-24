#pragma once
#include <nvwa_common/depth_surface.hpp>
#include <nvwa_common/top_orientation.hpp>
#include <algorithm>
#include <cstdint>
#include <string>
namespace nvwa {
struct LogoBox {double x1=0,y1=0,x2=0,y2=0;};
struct TargetCube {
  uint32_t index=0;int class_id=-1;
  Eigen::Isometry3d camera_object=Eigen::Isometry3d::Identity();
  uint8_t supported_faces=0;
  bool geometry_verified=false;
};
struct LogoBinding {
  std::optional<uint32_t> index;
  int face=-1;
  Eigen::Vector3d center_map=Eigen::Vector3d::Zero();
  std::string reason="NO_UNIQUE_TARGET";
};
inline double targetEdge(int cls){return cls==2?.2:(cls==0||cls==1)?.35:0.;}
// All objects are from a complete single acquisition, including other classes.
// Reject competing silhouettes even behind the proposed target: this is
// conservative identity screening, not a semantic identification of printed art.
inline LogoBinding bindLogoTarget(const std::vector<TargetCube>& cubes,const LogoBox& box,
    const DepthFrame& depth,const CameraIntrinsics& K,const Eigen::Isometry3d& map_camera,
    int cls,const Eigen::Vector3d& region_center,double radius,
    const std::optional<Eigen::Vector3d>& locked_center={}){
  LogoBinding out;
  if(cubes.empty()||cubes.size()>32||!depth.valid()||!K.valid()||
     !std::isfinite(K.fx)||!std::isfinite(K.fy)||!std::isfinite(K.cx)||!std::isfinite(K.cy)||
     !map_camera.matrix().allFinite()||!validFaceRotation(map_camera.linear())||
     targetEdge(cls)<=0||!region_center.allFinite()||!std::isfinite(radius)||radius<=0||radius>.25||
     (locked_center&&!locked_center->allFinite())||
     !std::isfinite(box.x1)||!std::isfinite(box.y1)||!std::isfinite(box.x2)||!std::isfinite(box.y2)||
     box.x1<2||box.y1<2||box.x2>=double(depth.width)-2||box.y2>=double(depth.height)-2||
     box.x2-box.x1<6||box.y2-box.y1<6){out.reason="INVALID_INPUT";return out;}
  const TargetCube* selected=nullptr;unsigned eligible=0;
  std::vector<std::array<double,4>> bounds;
  for(const auto& c:cubes){
    const double edge=targetEdge(c.class_id);
    if(edge<=0||!c.camera_object.matrix().allFinite()||!validFaceRotation(c.camera_object.linear())){
      out.reason="INVALID_FRAME_GEOMETRY";return out;
    }
    std::array<double,4> b{INFINITY,INFINITY,-INFINITY,-INFINITY};
    for(const auto& p:cuboidCorners(edge)){
      const Eigen::Vector3d q=c.camera_object*p;
      if(!q.allFinite()||q.z()<=.05){out.reason="INVALID_FRAME_GEOMETRY";return out;}
      const double u=K.fx*q.x()/q.z()+K.cx,v=K.fy*q.y()/q.z()+K.cy;
      if(!std::isfinite(u)||!std::isfinite(v))return out;
      b[0]=std::min(b[0],u);b[1]=std::min(b[1],v);b[2]=std::max(b[2],u);b[3]=std::max(b[3],v);
    }
    bounds.push_back(b);
    const Eigen::Vector3d center=map_camera*c.camera_object*Eigen::Vector3d(0,0,edge/2);
    if(c.class_id==cls&&(center-region_center).norm()<=radius){
      ++eligible;selected=&c;out.center_map=center;
    }
  }
  if(eligible!=1||!selected||!selected->geometry_verified||!selected->supported_faces)return out;
  if(locked_center&&(out.center_map-*locked_center).norm()>.03){out.reason="TARGET_MOVED";return out;}
  for(size_t i=0;i<cubes.size();++i){
    if(&cubes[i]==selected)continue;
    const auto& b=bounds[i];
    if(box.x1<=b[2]+3&&box.x2>=b[0]-3&&box.y1<=b[3]+3&&box.y2>=b[1]-3){
      out.reason="COMPETING_CUBE_PROJECTION";return out;
    }
  }
  const double edge=targetEdge(cls);
  const Eigen::Isometry3d inv=selected->camera_object.inverse();
  int face=-1;
  // Expanded corners and center lattice must hit the same supported visible
  // face; every sample also needs actual local depth, not only global coverage.
  for(int y=0;y<5;++y)for(int x=0;x<5;++x){
    const double u=box.x1-1+(box.x2-box.x1+2)*x/4.,v=box.y1-1+(box.y2-box.y1+2)*y/4.;
    const Eigen::Vector3d ray=inv.linear()*Eigen::Vector3d((u-K.cx)/K.fx,(v-K.cy)/K.fy,1);
    auto hit=predictedCuboidHit(inv.translation(),ray,edge);
    if(!hit||!(selected->supported_faces&(1u<<hit->face))||
       (face>=0&&hit->face!=face)){out.reason="LOGO_NOT_ON_SINGLE_SUPPORTED_FACE";return out;}
    face=hit->face;
    const auto px=size_t(std::lround(u)),py=size_t(std::lround(v));
    if(px>=depth.width||py>=depth.height)return out;
    const double d=depth.meters[py*depth.width+px];
    if(!std::isfinite(d)||d<=0||std::abs(d-hit->depth)>.02){out.reason="LOGO_DEPTH_MISMATCH";return out;}
  }
  if(faceVisibilityCos(selected->camera_object,face,edge)<.3){out.reason="GRAZING_FACE";return out;}
  out.index=selected->index;out.face=face;out.reason="TARGET_FACE_DEPTH_BOUND";return out;
}
}

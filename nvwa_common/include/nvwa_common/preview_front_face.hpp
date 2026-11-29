#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/preview_tower_pose.hpp>
namespace nvwa {
// Recover a square face using original indexed RGB points intersected with
// the independently fitted depth plane. Require actual depth support over
// the full rectangle, not a hallucinated back face or an occluded patch.
inline std::optional<LocalCube> previewFrontFaceCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,
    const std::array<TowerPoseKeypoint,8>& kp,const cv::Mat& K,const cv::Mat& D,
    int width,int height){
  if(!m.single_face||cloud.size()<80||cloud.size()>1600||
     (std::abs(edge-.35)>.001&&std::abs(edge-.20)>.001))return std::nullopt;
  const auto& plane=*m.single_face;
  if(std::abs(plane.normal.z())<.65||plane.rmse>.006)return std::nullopt;
  constexpr int faces[6][4]={{0,1,2,3},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
  std::optional<LocalCube> best;
  for(const auto& ids:faces){
    std::vector<cv::Point2d> pixels, rays;
    for(int i:ids){const auto& p=kp[i];
      if(!std::isfinite(p.confidence)||p.confidence<.5||!std::isfinite(p.x)||!std::isfinite(p.y)||
         p.x<3||p.y<3||p.x>=width-3||p.y>=height-3)break;
      pixels.emplace_back(p.x,p.y);
    }
    if(pixels.size()!=4)continue;
    cv::undistortPoints(pixels,rays,K,D);
    FaceOutline f;bool valid=true;
    for(size_t i=0;i<4;++i){
      const Eigen::Vector3d ray(rays[i].x,rays[i].y,1.);
      const double denom=plane.normal.dot(ray);
      if(std::abs(denom)<.30){valid=false;break;}
      const double z=-plane.offset/denom;
      if(!std::isfinite(z)||z<.15||z>4.){valid=false;break;}
      f.corners[i]=ray*z;
    }
    if(!valid)continue;
    for(size_t i=0;i<4;++i)
      if(!nearSize((f.corners[(i+1)%4]-f.corners[i]).norm(),edge,.025))valid=false;
    if(!valid)continue;
    const Eigen::Vector3d u=f.corners[1]-f.corners[0],v=f.corners[3]-f.corners[0];
    if(std::abs(u.normalized().dot(v.normalized()))>.08||
       (f.corners[2]-f.corners[1]-v).norm()>.020)continue;
    const Eigen::Vector3d x=u.normalized(),y=v.normalized();
    const Eigen::Vector3d fc=faceCenter(f);
    const double tol=.020;
    std::array<std::array<bool,5>,4> bins{};
    std::array<bool,16> interior{};
    size_t good=0;
    for(const auto& pt:cloud){
      if(std::abs(signedDistance(plane,pt))>.010)continue;
      const Eigen::Vector3d d=pt-fc;
      const double a=d.dot(x),b=d.dot(y),h=edge*.5;
      if(std::abs(a)>h+tol||std::abs(b)>h+tol)continue;
      ++good;
      if(std::abs(a)<=h&&std::abs(b)<=h){
        const int i=std::clamp(int(4*(a+h)/edge),0,3),j=std::clamp(int(4*(b+h)/edge),0,3);
        interior[i*4+j]=true;
      }
      for(size_t i=0;i<4;++i){
        const Eigen::Vector3d s=f.corners[(i+1)%4]-f.corners[i],q=pt-f.corners[i];
        const double t=q.dot(s)/s.squaredNorm();
        if(t>=0&&t<=1&&(q-t*s).norm()<=tol)bins[i][std::min(4,int(t*5))]=true;
      }
    }
    if(good<.85*cloud.size()||std::count(interior.begin(),interior.end(),true)<14)continue;
    for(size_t i=0;i<4;++i)f.side_supported[i]=std::count(bins[i].begin(),bins[i].end(),true)>=4;
    if(!std::all_of(f.side_supported.begin(),f.side_supported.end(),[](bool b){return b;}))continue;
    for(size_t i=0;i<4;++i)f.corner_supported[i]=std::count_if(cloud.begin(),cloud.end(),[&](const auto& pt){
      return (pt-f.corners[i]).norm()<=.035;
    })>=2;
    if(std::count(f.corner_supported.begin(),f.corner_supported.end(),true)<2)continue;
    MeasuredCuboid supported;supported.plane_count=1;supported.outlines.push_back(f);
    auto cube=fitLocalCube(supported,cloud,edge,false,Eigen::Vector3d(0,-1,0));
    if(!cube)continue;
    // Orthonormalize the axes after bounded measurement noise.
    cube->axes.col(1)=cube->axes.col(2).cross(cube->axes.col(0)).normalized();
    if(best&&(best->center-cube->center).norm()>.025)return std::nullopt;
    if(!best||cube->coverage>best->coverage)best=cube;
  }
  return best;
}
}

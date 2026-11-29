#pragma once
#include <nvwa_common/geometry.hpp>
#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <array>
#include <limits>
#include <string>
namespace nvwa {
struct TowerPoseKeypoint {double x=0,y=0,confidence=0;};
struct TowerPosePreview {
  bool valid=false;
  std::string source="UNKNOWN",pnp_reason="NOT_RUN";
  Eigen::Vector3d bottom=Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation=Eigen::Matrix3d::Identity();
  double yaw=0,pitch=0,roll=0,pnp_rms=-1,center_delta=-1,axis_delta=-1;
  int points=0;
};
// Optical coordinates x right, y down, z forward; assumed-level frame
// x right, y forward, z up. Choose a square symmetry representative,
// not a uniquely observable physical heading.
inline Eigen::Matrix3d towerUprightAxes(const Eigen::Matrix3d& a,const Eigen::Vector3d& preferred){
  const Eigen::Vector3d up(0,-1,0);
  int k=0;for(int j=1;j<3;++j)if(std::abs(a.col(j).dot(up))>std::abs(a.col(k).dot(up)))k=j;
  Eigen::Vector3d z=a.col(k);if(z.dot(up)<0)z=-z;
  int i=(k+1)%3,j=(k+2)%3;
  if(std::abs(a.col(j).dot(preferred))>std::abs(a.col(i).dot(preferred)))i=j;
  Eigen::Vector3d x=a.col(i);if(x.dot(preferred)<0)x=-x;
  Eigen::Matrix3d out;out.col(0)=x;out.col(1)=z.cross(x).normalized();out.col(2)=z;
  return out;
}
inline TowerPosePreview previewTowerPose(const Eigen::Vector3d& depth_center,
    const Eigen::Matrix3d& depth_axes,double edge,const std::array<TowerPoseKeypoint,8>& keypoints,
    const cv::Mat& K,const cv::Mat& D,int width,int height,bool allow_pnp){
  TowerPosePreview out;
  if(!depth_center.allFinite()||depth_center.z()<=.15||!depth_axes.allFinite()||
     !std::isfinite(edge)||edge<.30||edge>.40||
     (depth_axes.transpose()*depth_axes-Eigen::Matrix3d::Identity()).norm()>.02||
     std::abs(depth_axes.determinant()-1.)>.02)return out;
  Eigen::Matrix3d R=towerUprightAxes(depth_axes,Eigen::Vector3d::UnitX());
  if(R.col(2).dot(Eigen::Vector3d(0,-1,0))<.9659)return out;
  Eigen::Vector3d center=depth_center;
  out.valid=true;out.source="DEPTH";out.pnp_reason="NO_ASSOCIATED_POSE";
  if(allow_pnp){
    out.pnp_reason="INSUFFICIENT_NONPLANAR_POINTS";
    std::vector<cv::Point3d> object;std::vector<cv::Point2d> pixels;
    const auto corners=cuboidCorners(edge);
    for(size_t i=0;i<8;++i){
      const auto& p=keypoints[i];
      if(!std::isfinite(p.confidence)||p.confidence<.5||!std::isfinite(p.x)||!std::isfinite(p.y)||
         p.x<0||p.y<0||p.x>=width||p.y>=height)continue;
      const auto& v=corners[i];
      object.emplace_back(v.x(),v.y(),v.z()-edge*.5);pixels.emplace_back(p.x,p.y);
    }
    out.points=int(object.size());
    if(object.size()>=5){
      // Any five distinct cube vertices are non-coplanar. No generated
      // depth projections are fed to PnP; only original indexed YOLO points.
      out.pnp_reason="PNP_FAILED";
      try{
        cv::Mat rv,tv;
        if(cv::solvePnP(object,pixels,K,D,rv,tv,false,cv::SOLVEPNP_EPNP)&&
           cv::solvePnP(object,pixels,K,D,rv,tv,true,cv::SOLVEPNP_ITERATIVE)){
          cv::Mat mat;cv::Rodrigues(rv,mat);
          Eigen::Matrix3d pR;for(int i=0;i<3;++i)for(int j=0;j<3;++j)pR(i,j)=mat.at<double>(i,j);
          const Eigen::Vector3d pc(tv.at<double>(0),tv.at<double>(1),tv.at<double>(2));
          if(pR.allFinite()&&pc.allFinite()){
            std::vector<cv::Point2d> uv;cv::projectPoints(object,rv,tv,K,D,uv);
            double sq=0.,worst=0.;bool front=true;
            for(size_t i=0;i<object.size();++i){
              const auto& v=object[i];const Eigen::Vector3d q=pR*Eigen::Vector3d(v.x,v.y,v.z)+pc;
              front=front&&q.allFinite()&&q.z()>.1;
              const double err=cv::norm(uv[i]-pixels[i]);sq+=err*err;worst=std::max(worst,err);
            }
            out.pnp_rms=std::sqrt(sq/object.size());
            out.center_delta=(pc-depth_center).norm();
            const Eigen::Matrix3d aligned=towerUprightAxes(pR,R.col(0));
            out.axis_delta=std::acos(std::clamp(((R.transpose()*aligned).trace()-1.)*.5,-1.,1.))*180./3.141592653589793;
            out.pnp_reason="DEPTH_PNP_CONFLICT";
            if(front&&std::isfinite(out.pnp_rms)&&out.pnp_rms<=6.&&worst<=12.&&
               out.center_delta<=.045&&out.axis_delta<=12.){
              // Depth dominates; weights are engineering priors, not a
              // calibrated covariance. The raw disagreement remains visible.
              center=.75*depth_center+.25*pc;
              R=Eigen::Quaterniond(R).slerp(.25,Eigen::Quaterniond(aligned)).normalized().toRotationMatrix();
              out.source="DEPTH_PNP";out.pnp_reason="AGREES";
            }
          }
        }
      }catch(const cv::Exception&){out.pnp_reason="PNP_EXCEPTION";}
    }
  }
  out.rotation=R;out.bottom=center-R.col(2)*edge*.5;
  Eigen::Matrix3d level;level<<1,0,0,0,0,1,0,-1,0;
  const Eigen::Matrix3d A=level*R;
  constexpr double deg=180./3.141592653589793;
  out.yaw=std::remainder(std::atan2(A(1,0),A(0,0))*deg,90.);
  out.pitch=std::asin(std::clamp(-A(2,0),-1.,1.))*deg;
  out.roll=std::atan2(A(2,1),A(2,2))*deg;
  return out;
}
}

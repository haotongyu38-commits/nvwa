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
  std::string source="UNKNOWN",pnp_reason="NOT_RUN",pnp_method="NONE";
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
    const auto corners=cuboidCorners(edge);
    std::array<bool,8> usable{};
    std::vector<int> all;
    for(int i=0;i<8;++i){
      const auto& p=keypoints[i];
      if(!std::isfinite(p.confidence)||p.confidence<.5||!std::isfinite(p.x)||!std::isfinite(p.y)||
         p.x<0||p.y<0||p.x>=width||p.y>=height)continue;
      usable[i]=true;all.push_back(i);
    }
    out.points=int(all.size());
    out.pnp_reason="INSUFFICIENT_POINTS";
    struct Candidate {
      Eigen::Vector3d center=Eigen::Vector3d::Zero();
      Eigen::Matrix3d axes=Eigen::Matrix3d::Identity();
      double rms=0.,delta=0.,angle=0.,score=0.;
      int count=0;
      std::string method;
    };
    std::vector<Candidate> accepted;
    auto solve=[&](const std::vector<int>& ids,bool planar){
      std::vector<cv::Point3d> object;std::vector<cv::Point2d> pixels;
      for(int i:ids){
        const auto& v=corners[i];const auto& p=keypoints[i];
        object.emplace_back(v.x(),v.y(),v.z()-edge*.5);pixels.emplace_back(p.x,p.y);
      }
      std::vector<cv::Mat> rvs,tvs;
      if(planar){
        double area=0.;
        for(size_t i=0;i<pixels.size();++i){const auto& a=pixels[i];const auto& b=pixels[(i+1)%pixels.size()];area+=a.x*b.y-a.y*b.x;}
        if(std::abs(area)<200.)return;
        cv::solvePnPGeneric(object,pixels,K,D,rvs,tvs,false,cv::SOLVEPNP_IPPE);
      }else{
        cv::Mat rv,tv;
        if(cv::solvePnP(object,pixels,K,D,rv,tv,false,cv::SOLVEPNP_EPNP)&&
           cv::solvePnP(object,pixels,K,D,rv,tv,true,cv::SOLVEPNP_ITERATIVE)){
          rvs.push_back(rv);tvs.push_back(tv);
        }
      }
      for(size_t j=0;j<rvs.size()&&j<tvs.size();++j){
        cv::Mat mat;cv::Rodrigues(rvs[j],mat);
        Eigen::Matrix3d pR;for(int i=0;i<3;++i)for(int k=0;k<3;++k)pR(i,k)=mat.at<double>(i,k);
        const auto& tv=tvs[j];
        const Eigen::Vector3d pc(tv.at<double>(0),tv.at<double>(1),tv.at<double>(2));
        if(!pR.allFinite()||!pc.allFinite())continue;
        std::vector<cv::Point2d> uv;cv::projectPoints(object,rvs[j],tv,K,D,uv);
        double sq=0.,worst=0.;bool front=true;
        Eigen::Vector3d face=Eigen::Vector3d::Zero();
        for(size_t i=0;i<object.size();++i){
          const auto& v=object[i];const Eigen::Vector3d q=pR*Eigen::Vector3d(v.x,v.y,v.z)+pc;
          front=front&&q.allFinite()&&q.z()>.1;face+=q;
          const double err=cv::norm(uv[i]-pixels[i]);sq+=err*err;worst=std::max(worst,err);
        }
        if(planar){
          face/=double(object.size());
          const Eigen::Vector3d normal=(face-pc).normalized();
          if(normal.dot(face.normalized())>-.30)continue; // no hidden back-face solution
        }
        const double rms=std::sqrt(sq/object.size()),delta=(pc-depth_center).norm();
        const Eigen::Matrix3d aligned=towerUprightAxes(pR,R.col(0));
        const double angle=std::acos(std::clamp(((R.transpose()*aligned).trace()-1.)*.5,-1.,1.))*180./3.141592653589793;
        const double score=rms/6.+delta/.045+angle/12.;
        if(!std::isfinite(score))continue;
        if(out.pnp_rms<0||score<out.pnp_rms/6.+out.center_delta/.045+out.axis_delta/12.){
          out.pnp_rms=rms;out.center_delta=delta;out.axis_delta=angle;
        }
        if(front&&rms<=6.&&worst<=12.&&delta<=.045&&angle<=12.)
          accepted.push_back({pc,aligned,rms,delta,angle,score,int(ids.size()),planar?"IPPE_FACE":"EPNP"});
      }
    };
    try{
      out.pnp_reason="DEPTH_PNP_CONFLICT";
      if(all.size()>=5)solve(all,false);
      // When looking straight at a cube only four visible face points may
      // be reliable. Test indexed coplanar faces with IPPE, including both
      // solutions, and select by independent depth center/orientation.
      if(accepted.empty()&&all.size()>=4){
        constexpr int faces[6][4]={{0,1,2,3},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
        for(const auto& f:faces){
          std::vector<int> ids(f,f+4);
          if(std::all_of(ids.begin(),ids.end(),[&](int i){return usable[i];}))solve(ids,true);
        }
      }
      if(all.size()<4)out.pnp_reason="INSUFFICIENT_POINTS";
      if(!accepted.empty()){
        std::sort(accepted.begin(),accepted.end(),[](const auto& a,const auto& b){return a.score<b.score;});
        const auto& a=accepted.front();
        bool ambiguous=false;
        for(size_t i=1;i<accepted.size();++i){
          const auto& b=accepted[i];
          if(b.score-a.score>.25)break;
          if((a.center-b.center).norm()>.020||
             (a.axes-b.axes).norm()>.20)ambiguous=true;
        }
        if(ambiguous)out.pnp_reason="AMBIGUOUS_PNP";
        else{
          center=.75*depth_center+.25*a.center;
          R=Eigen::Quaterniond(R).slerp(.25,Eigen::Quaterniond(a.axes)).normalized().toRotationMatrix();
          out.source="DEPTH_PNP";out.pnp_reason="AGREES";out.pnp_method=a.method;
          out.points=a.count;out.pnp_rms=a.rms;out.center_delta=a.delta;out.axis_delta=a.angle;
        }
      }
    }catch(const cv::Exception&){out.pnp_reason="PNP_EXCEPTION";}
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

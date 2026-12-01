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
  double pnp_weight=0.;
  int aligned_base_layers=1;
  Eigen::Vector3d gravity_up{0,-1,0};
};
// Optical coordinates x right, y down, z forward; assumed-level frame
// x right, y forward, z up. Choose a square symmetry representative,
// not a uniquely observable physical heading.
inline Eigen::Matrix3d towerUprightAxes(const Eigen::Matrix3d& a,const Eigen::Vector3d& preferred,
    const Eigen::Vector3d& up=Eigen::Vector3d(0,-1,0)){
  int k=0;for(int j=1;j<3;++j)if(std::abs(a.col(j).dot(up))>std::abs(a.col(k).dot(up)))k=j;
  Eigen::Vector3d z=a.col(k);if(z.dot(up)<0)z=-z;
  int i=(k+1)%3,j=(k+2)%3;
  if(std::abs(a.col(j).dot(preferred))>std::abs(a.col(i).dot(preferred)))i=j;
  Eigen::Vector3d x=a.col(i);if(x.dot(preferred)<0)x=-x;
  Eigen::Matrix3d out;out.col(0)=x;out.col(1)=z.cross(x).normalized();out.col(2)=z;
  return out;
}
// The depth fitter allows small nonorthogonality in measured boundaries.
// Repair that bounded noise before quaternion conversion, but reject a
// malformed basis or reflection instead of manufacturing a valid rotation.
inline std::optional<Eigen::Matrix3d> towerMetricRotation(const Eigen::Matrix3d& a){
  if(!a.allFinite()||(a.transpose()*a-Eigen::Matrix3d::Identity()).norm()>.15||
     std::abs(a.determinant()-1.)>.08)return std::nullopt;
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(a,Eigen::ComputeFullU|Eigen::ComputeFullV);
  Eigen::Matrix3d R=svd.matrixU()*svd.matrixV().transpose();
  if(R.determinant()<0.||!R.allFinite())return std::nullopt;
  return R;
}
inline void towerPoseAngles(TowerPosePreview& out){
  Eigen::Matrix3d level;level<<1,0,0,0,0,1,0,-1,0;
  const Eigen::Matrix3d A=level*opticalGravityLevelRotation(out.gravity_up)*out.rotation;
  constexpr double deg=180./3.141592653589793;
  out.yaw=std::remainder(std::atan2(A(1,0),A(0,0))*deg,90.);
  out.pitch=std::asin(std::clamp(-A(2,0),-1.,1.))*deg;
  out.roll=std::atan2(A(2,1),A(2,2))*deg;
}
inline double towerRotationDifference(const Eigen::Matrix3d& a,const Eigen::Matrix3d& b){
  return std::acos(std::clamp(((a.transpose()*b).trace()-1.)*.5,-1.,1.))*180./3.141592653589793;
}
inline TowerPosePreview previewTowerPose(const Eigen::Vector3d& depth_center,
    const Eigen::Matrix3d& depth_axes,double edge,const std::array<TowerPoseKeypoint,8>& keypoints,
    const cv::Mat& K,const cv::Mat& D,int width,int height,bool allow_pnp,double coverage=1.,size_t planes=2,bool shared_corners=false,
    const Eigen::Vector3d& gravity_up=Eigen::Vector3d(0,-1,0)){
  TowerPosePreview out;out.gravity_up=gravity_up;
  (void)planes; // retained for source compatibility and external diagnostics
  if(!depth_center.allFinite()||depth_center.z()<=.15||!depth_axes.allFinite()||
     !std::isfinite(edge)||edge<.30||edge>.40)return out;
  const auto metric=towerMetricRotation(depth_axes);
  if(!metric)return out;
  Eigen::Matrix3d R=towerUprightAxes(*metric,Eigen::Vector3d::UnitX(),gravity_up);
  if(R.col(2).dot(gravity_up)<.9659)return out;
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
        const Eigen::Matrix3d aligned=towerUprightAxes(pR,R.col(0),gravity_up);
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
          // Bounded heuristic: prefer independently supported high-quality
          // vision when the depth surface is weak, but limit shared-corner
          // recovery because it is correlated with the RGB PnP estimate.
          const double dq=std::isfinite(coverage)?std::clamp(coverage,0.,1.):1.;
          const double agreement=std::clamp(1.-.5*a.rms/6.-.25*a.delta/.045-.25*a.angle/12.,0.,1.);
          // Raw face count can oscillate as a grazing side enters/leaves view.
          // Use coverage and measured agreement, not a discrete face-count
          // switch, for the independent PnP prior.
          const double prior=shared_corners?.12:.30;
          out.pnp_weight=std::clamp(prior*(1.+.5*(1.-dq))*agreement,.05,shared_corners?.15:.40);
          center=(1.-out.pnp_weight)*depth_center+out.pnp_weight*a.center;
          R=Eigen::Quaterniond(R).slerp(out.pnp_weight,Eigen::Quaterniond(a.axes)).normalized().toRotationMatrix();
          out.source="DEPTH_PNP";out.pnp_reason="AGREES";out.pnp_method=a.method;
          out.points=a.count;out.pnp_rms=a.rms;out.center_delta=a.delta;out.axis_delta=a.angle;
        }
      }
    }catch(const cv::Exception&){out.pnp_reason="PNP_EXCEPTION";}
  }
  out.rotation=R;out.bottom=center-R.col(2)*edge*.5;
  towerPoseAngles(out);
  return out;
}
// Upper 350 mm layers are not rigidly attached. Use at most a small
// orientation correction when contact and near-collinearity agree, never
// move the measured lowest base origin or use a free-rotating tower top.
inline bool refineTowerBaseOrientation(TowerPosePreview& pose,const Eigen::Vector3d& upper_center,
    const Eigen::Matrix3d& upper_axes,double coverage,double height){
  if(!pose.valid||!upper_center.allFinite()||!std::isfinite(coverage)||coverage<.85||
     !std::isfinite(height)||height<=0.)return false;
  const auto metric=towerMetricRotation(upper_axes);
  if(!metric)return false;
  const Eigen::Matrix3d R=towerUprightAxes(*metric,pose.rotation.col(0),pose.gravity_up);
  const Eigen::Vector3d delta=upper_center-pose.bottom;
  const double vertical=delta.dot(pose.rotation.col(2));
  if(std::abs(vertical-height)>.025||
     (delta-vertical*pose.rotation.col(2)).norm()>.025||
     towerRotationDifference(pose.rotation,R)>5.)return false;
  pose.rotation=Eigen::Quaterniond(pose.rotation).slerp(.15,Eigen::Quaterniond(R)).normalized().toRotationMatrix();
  ++pose.aligned_base_layers;
  towerPoseAngles(pose);
  return true;
}
}

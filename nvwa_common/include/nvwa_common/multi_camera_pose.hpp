#pragma once
#include <nvwa_common/pose_hypothesis.hpp>
#include <set>
namespace nvwa {
struct CameraCubeEvidence {
  Eigen::Isometry3d map_camera=Eigen::Isometry3d::Identity();
  Eigen::Isometry3d map_object=Eigen::Isometry3d::Identity();
  CameraIntrinsics K;
  std::array<std::optional<Eigen::Vector2d>,8> pixels{};
  std::array<double,8> confidence{};
  // Already transformed with the actual aligned-depth acquisition TF.
  std::array<std::optional<Eigen::Vector3d>,8> measured_map{};
};
struct JointCubeResult {
  Eigen::Isometry3d map_object=Eigen::Isometry3d::Identity();
  std::array<double,2> pixel_rmse{INFINITY,INFINITY},corner_rmse{INFINITY,INFINITY};
  std::array<int,2> pixel_count{},corner_count{};
  int distinct_measured_corners=0;
  double condition=INFINITY;
  bool valid=false;
};
// The output uses view A's raw CAD labels; do not attach B's face colors to it.
inline JointCubeResult jointCubePose(const std::array<CameraCubeEvidence,2>& views,double edge){
  JointCubeResult out;
  if(!std::isfinite(edge)||edge<=0)return out;
  const auto cad=cuboidCorners(edge);
  const Eigen::Vector3d offset(0,0,edge/2);
  const auto& a=views[0];const auto& b=views[1];
  for(const auto& v:views)if(!v.K.valid()||!v.map_camera.matrix().allFinite()||
     !v.map_object.matrix().allFinite()||!validFaceRotation(v.map_camera.linear())||
     !validFaceRotation(v.map_object.linear()))return out;
  // Distinct viewpoints and equivalent physical geometry are both mandatory.
  if((a.map_camera.translation()-b.map_camera.translation()).norm()<.05||
     !equivalentCubeGeometry(a.map_object,b.map_object,edge,.04))return out;
  std::array<std::array<int,8>,2> remap{};
  uint8_t used=0;
  for(int j=0;j<8;++j){
    remap[0][j]=j;
    int best=-1;double dmin=INFINITY;
    for(int k=0;k<8;++k)if(!(used&(1u<<k))){
      const double d=(b.map_object*cad[j]-a.map_object*cad[k]).norm();
      if(d<dmin){best=k;dmin=d;}
    }
    if(best<0||dmin>.04)return out;
    remap[1][j]=best;used|=uint8_t(1u<<best);
  }
  Eigen::Matrix3d R=a.map_object.linear();
  Eigen::Vector3d center=a.map_object*offset;
  std::array<Eigen::Isometry3d,2> camera_map{a.map_camera.inverse(),b.map_camera.inverse()};
  std::set<int> distinct;
  for(int i=0;i<2;++i)for(int j=0;j<8;++j){
    const auto& v=views[i];
    if(v.pixels[j]&&v.pixels[j]->allFinite()&&std::isfinite(v.confidence[j])&&v.confidence[j]>=.3&&v.confidence[j]<=1)++out.pixel_count[i];
    if(v.measured_map[j]){
      if(!v.measured_map[j]->allFinite()||
         (*v.measured_map[j]-v.map_object*cad[j]).norm()>.025)return out;
      ++out.corner_count[i];distinct.insert(remap[i][j]);
    }
  }
  out.distinct_measured_corners=distinct.size();
  if(out.pixel_count[0]<4||out.pixel_count[1]<4||out.corner_count[0]<1||out.corner_count[1]<1)return out;
  // Optimize about the cube center, avoiding poor conditioning from map origin.
  using H6=Eigen::Matrix<double,6,6>;using V6=Eigen::Matrix<double,6,1>;
  for(int iteration=0;iteration<25;++iteration){
    H6 H=H6::Zero();V6 g=V6::Zero();
    for(int i=0;i<2;++i)for(int j=0;j<8;++j){
      const auto& v=views[i];
      const Eigen::Vector3d arm=R*(cad[remap[i][j]]-offset),p=center+arm;
      const Eigen::Vector3d q=camera_map[i]*p;
      if(!q.allFinite()||q.z()<=.05)return out;
      Eigen::Matrix<double,3,6> A;
      A.leftCols<3>().setIdentity();A.rightCols<3>()=-skew3(arm);
      if(v.pixels[j]&&v.pixels[j]->allFinite()&&std::isfinite(v.confidence[j])&&v.confidence[j]>=.3&&v.confidence[j]<=1){
        Eigen::Matrix<double,2,3> D;
        D<<v.K.fx/q.z(),0,-v.K.fx*q.x()/(q.z()*q.z()),
           0,v.K.fy/q.z(),-v.K.fy*q.y()/(q.z()*q.z());
        const Eigen::Vector2d e=Eigen::Vector2d(v.K.fx*q.x()/q.z()+v.K.cx,v.K.fy*q.y()/q.z()+v.K.cy)-*v.pixels[j];
        const Eigen::Matrix<double,2,6> J=D*camera_map[i].linear()*A;
        const double w=v.confidence[j]*huberWeight(e.norm(),4.);
        H.noalias()+=w*J.transpose()*J;g.noalias()+=w*J.transpose()*e;
      }
      if(v.measured_map[j]){
        const Eigen::Vector3d e=p-*v.measured_map[j];
        const double w=1e4*huberWeight(e.norm(),.01);
        H.noalias()+=w*A.transpose()*A;g.noalias()+=w*A.transpose()*e;
      }
    }
    Eigen::SelfAdjointEigenSolver<H6> eig(H);
    if(eig.info()!=Eigen::Success||eig.eigenvalues()[0]<=1e-9)return out;
    out.condition=eig.eigenvalues()[5]/eig.eigenvalues()[0];
    if(!std::isfinite(out.condition)||out.condition>1e8)return out;
    V6 step=(H+1e-5*H6::Identity()).ldlt().solve(-g);
    if(!step.allFinite())return out;
    step*=std::min({1.,.02/std::max(step.head<3>().norm(),1e-12),.05/std::max(step.tail<3>().norm(),1e-12)});
    center+=step.head<3>();const Eigen::Vector3d w=step.tail<3>();
    if(w.norm()>1e-12)R=Eigen::AngleAxisd(w.norm(),w.normalized()).toRotationMatrix()*R;
    if(step.norm()<1e-8)break;
  }
  out.map_object.linear()=R;out.map_object.translation()=center-R*offset;
  for(int i=0;i<2;++i){
    double pixels=0,corners=0;
    for(int j=0;j<8;++j){
      const auto& v=views[i];const Eigen::Vector3d p=out.map_object*cad[remap[i][j]],q=camera_map[i]*p;
      if(!q.allFinite()||q.z()<=.05)return out;
      if(v.pixels[j]&&v.pixels[j]->allFinite()&&std::isfinite(v.confidence[j])&&v.confidence[j]>=.3&&v.confidence[j]<=1){
        const Eigen::Vector2d e=Eigen::Vector2d(v.K.fx*q.x()/q.z()+v.K.cx,v.K.fy*q.y()/q.z()+v.K.cy)-*v.pixels[j];
        pixels+=e.squaredNorm();
      }
      if(v.measured_map[j]){
        const double d=(p-*v.measured_map[j]).norm();if(d>.025)return out;corners+=d*d;
      }
    }
    out.pixel_rmse[i]=std::sqrt(pixels/out.pixel_count[i]);
    out.corner_rmse[i]=std::sqrt(corners/out.corner_count[i]);
    if(!std::isfinite(out.pixel_rmse[i])||out.pixel_rmse[i]>3||
       !std::isfinite(out.corner_rmse[i])||out.corner_rmse[i]>.015||
       !equivalentCubeGeometry(out.map_object,views[i].map_object,edge,.04))return out;
  }
  out.valid=true;return out;
}
}

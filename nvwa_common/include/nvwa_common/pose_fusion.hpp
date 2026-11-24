#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>
namespace nvwa {
struct CameraIntrinsics {
  double fx=0,fy=0,cx=0,cy=0;
  bool valid() const {return std::isfinite(fx)&&std::isfinite(fy)&&fx>0&&fy>0&&std::isfinite(cx)&&std::isfinite(cy);}
};
struct CornerMeasurement {
  Eigen::Vector3d point_object=Eigen::Vector3d::Zero(); // CAD vertex local
  std::optional<Eigen::Vector2d> yolo_pixel;           // 2D semantic evidence
  std::optional<Eigen::Vector3d> depth_corner_camera;  // 3D *measured* corner
  double weight_2d=1.0,weight_3d=1.0;
};
struct PoseFusionResult {
  Eigen::Isometry3d camera_object=Eigen::Isometry3d::Identity();
  double reprojection_rmse_px=INFINITY;
  double corner_rmse_m=INFINITY;
  double information_condition=INFINITY;
  int iterations=0, used_2d=0, used_3d=0;
  bool valid=false;
};
inline Eigen::Matrix3d skew3(const Eigen::Vector3d& p) {
  Eigen::Matrix3d s;
  s<<0,-p.z(),p.y(),p.z(),0,-p.x(),-p.y(),p.x(),0;
  return s;
}
inline double huberWeight(double residual_norm,double delta) {
  return residual_norm<=delta?1.0:delta/std::max(residual_norm,1e-12);
}
inline PoseFusionResult refinePose(
    const std::vector<CornerMeasurement>& evidence,
    const CameraIntrinsics& K,
    const Eigen::Isometry3d& initial,
    int iterations=30,double huber_px=4.0,double huber_m=0.01) {
  PoseFusionResult result;result.camera_object=initial;
  if(!K.valid()||evidence.size()<3||iterations<1)return result;
  Eigen::Matrix<double,6,6> information=Eigen::Matrix<double,6,6>::Zero();
  for(int it=0;it<iterations;++it) {
    Eigen::Matrix<double,6,6> H=Eigen::Matrix<double,6,6>::Zero();
    Eigen::Matrix<double,6,1> g=Eigen::Matrix<double,6,1>::Zero();
    int rows=0;
    for(const auto& m:evidence) {
      if(!m.point_object.allFinite())continue;
      const Eigen::Vector3d p=result.camera_object*m.point_object;
      if(!p.allFinite()||p.z()<1e-4)continue;
      Eigen::Matrix<double,3,6> dP;
      dP.block<3,3>(0,0)=Eigen::Matrix3d::Identity();
      dP.block<3,3>(0,3)=-skew3(p);
      if(m.yolo_pixel && m.yolo_pixel->allFinite() && m.weight_2d>0) {
        const Eigen::Vector2d uv(K.fx*p.x()/p.z()+K.cx,
                                 K.fy*p.y()/p.z()+K.cy);
        const Eigen::Vector2d e=uv-*m.yolo_pixel;
        Eigen::Matrix<double,2,3> J;
        J<<K.fx/p.z(),0,-K.fx*p.x()/(p.z()*p.z()),
           0,K.fy/p.z(),-K.fy*p.y()/(p.z()*p.z());
        const auto A=J*dP;
        const double w=m.weight_2d*huberWeight(e.norm(),huber_px);
        H.noalias()+=w*A.transpose()*A;
        g.noalias()+=w*A.transpose()*e;
        rows+=2;
      }
      if(m.depth_corner_camera && m.depth_corner_camera->allFinite() &&
         m.weight_3d>0) {
        const Eigen::Vector3d e=p-*m.depth_corner_camera;
        const double w=m.weight_3d*huberWeight(e.norm(),huber_m);
        H.noalias()+=w*dP.transpose()*dP;
        g.noalias()+=w*dP.transpose()*e;
        rows+=3;
      }
    }
    if(rows<6)return result;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> solver(H);
    if(solver.info()!=Eigen::Success)return result;
    const auto sv=solver.eigenvalues();
    if(sv[0]<1e-10)return result; // underconstrained: do not fake a full pose
    information=H;
    Eigen::Matrix<double,6,1> step=(H+1e-5*Eigen::Matrix<double,6,6>::Identity()).ldlt().solve(-g);
    if(!step.allFinite())return result;
    // Prevent unstable optimizer steps from escaping local PnP initialization.
    double scale=std::min(1.0,0.05/std::max(step.head<3>().norm(),1e-12));
    scale=std::min(scale,0.10/std::max(step.tail<3>().norm(),1e-12));
    step*=scale;
    const auto omega=step.tail<3>();
    Eigen::Matrix3d R=Eigen::Matrix3d::Identity();
    if(omega.norm()>1e-12)
      R=Eigen::AngleAxisd(omega.norm(),omega.normalized()).toRotationMatrix();
    result.camera_object.linear()=R*result.camera_object.linear();
    result.camera_object.translation()=
      R*result.camera_object.translation()+step.head<3>();
    result.iterations=it+1;
    if(step.norm()<1e-8)break;
  }
  const auto values=Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>>(information).eigenvalues();
  if(values[0]>0)result.information_condition=values[5]/values[0];
  double pixel_sq=0,corner_sq=0;
  for(const auto& m:evidence) {
    const Eigen::Vector3d p=result.camera_object*m.point_object;
    if(p.z()<=0)continue;
    if(m.yolo_pixel && m.yolo_pixel->allFinite()) {
      Eigen::Vector2d uv(K.fx*p.x()/p.z()+K.cx,K.fy*p.y()/p.z()+K.cy);
      pixel_sq+=(uv-*m.yolo_pixel).squaredNorm();++result.used_2d;
    }
    if(m.depth_corner_camera && m.depth_corner_camera->allFinite()) {
      corner_sq+=(p-*m.depth_corner_camera).squaredNorm();++result.used_3d;
    }
  }
  if(result.used_2d)result.reprojection_rmse_px=std::sqrt(pixel_sq/result.used_2d);
  if(result.used_3d)result.corner_rmse_m=std::sqrt(corner_sq/result.used_3d);
  result.valid=(result.used_2d>=4||result.used_3d>=3)&&
    std::isfinite(result.information_condition)&&
    result.information_condition<1e12&&result.camera_object.matrix().allFinite()&&
    (result.used_2d==0||result.reprojection_rmse_px<10.0)&&
    (result.used_3d==0||result.corner_rmse_m<0.05);
  return result;
}
} // namespace nvwa

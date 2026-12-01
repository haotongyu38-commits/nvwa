#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>
namespace nvwa {
// A calibrated up vector is expressed in the original optical frame.
// This rotation is for gravity-dependent geometry only; camera projection
// must still use the original optical coordinates and camera intrinsics.
inline Eigen::Matrix3d opticalGravityLevelRotation(const Eigen::Vector3d& up){
  return Eigen::Quaterniond::FromTwoVectors(up,Eigen::Vector3d(0,-1,0)).toRotationMatrix();
}
using Plane=Eigen::Vector4d;
using Corners=std::array<Eigen::Vector3d,8>;
// R8: object origin at bottom face center, +Z up.
inline Corners cuboidCorners(double edge) {
  if (!(edge>0.0)) throw std::invalid_argument("edge");
  double h=edge/2.0;
  return {{{-h,-h,0},{h,-h,0},{h,h,0},{-h,h,0},
           {-h,-h,edge},{h,-h,edge},{h,h,edge},{-h,h,edge}}};
}
inline std::optional<Eigen::Vector3d> intersectThreePlanes(
    const std::array<Plane,3>& planes,double min_ratio=1e-3) {
  Eigen::Matrix3d A; Eigen::Vector3d b;
  for(int i=0;i<3;++i){
    double length=planes[i].head<3>().norm();
    if (!(length>1e-12) || !planes[i].allFinite()) return std::nullopt;
    A.row(i)=planes[i].head<3>().transpose()/length;
    b(i)=-planes[i][3]/length;
  }
  const auto singular=Eigen::JacobiSVD<Eigen::Matrix3d>(A,Eigen::ComputeFullU|Eigen::ComputeFullV);
  auto sv=singular.singularValues();
  if (sv(2)/sv(0)<min_ratio) return std::nullopt;
  return singular.solve(b);
}
struct RigidFit {
  Eigen::Matrix3d rotation=Eigen::Matrix3d::Identity();
  Eigen::Vector3d translation=Eigen::Vector3d::Zero();
  double rmse=0.0;
};
inline RigidFit fitRigid(const std::vector<Eigen::Vector3d>& model,
                         const std::vector<Eigen::Vector3d>& measured) {
  if(model.size()!=measured.size() || model.size()<3) throw std::invalid_argument("at least three matches");
  Eigen::Vector3d cx=Eigen::Vector3d::Zero(),cy=Eigen::Vector3d::Zero();
  for(size_t i=0;i<model.size();++i){
    if(!model[i].allFinite() || !measured[i].allFinite()) throw std::invalid_argument("nan");
    cx+=model[i];cy+=measured[i];
  }
  cx/=static_cast<double>(model.size());cy/=static_cast<double>(model.size());
  Eigen::Matrix3d H=Eigen::Matrix3d::Zero();
  for(size_t i=0;i<model.size();++i) H+=(model[i]-cx)*(measured[i]-cy).transpose();
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(H,Eigen::ComputeFullU|Eigen::ComputeFullV);
  const auto values=svd.singularValues();
  if(values(1)<1e-10) throw std::invalid_argument("collinear");
  Eigen::Matrix3d V=svd.matrixV(), U=svd.matrixU();
  Eigen::Matrix3d D=Eigen::Matrix3d::Identity();
  D(2,2)=(V*U.transpose()).determinant()<0.0?-1.0:1.0;
  RigidFit result;
  result.rotation=V*D*U.transpose();
  result.translation=cy-result.rotation*cx;
  double error=0.0;
  for(size_t i=0;i<model.size();++i)
    error+=(result.rotation*model[i]+result.translation-measured[i]).squaredNorm();
  result.rmse=std::sqrt(error/model.size());
  return result;
}
inline Eigen::Matrix4d mapToOdom(const Eigen::Matrix4d& map_base,
                                  const Eigen::Matrix4d& odom_base) {
  return map_base*odom_base.inverse();
}
}  // namespace nvwa

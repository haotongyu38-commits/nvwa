#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>
#include <vector>
namespace nvwa::geometry {
struct SphereFit {
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  double residual_rmse=0.0;
  double condition=INFINITY;
  bool valid=false;
};
// Known radius sphere observed by RGB-D: Gauss-Newton with Huber-like weights.
// Small spherical patch has poor observability; inspect the conditioning.
inline SphereFit fitSphere(const std::vector<Eigen::Vector3d>& points,
                           double radius,const Eigen::Vector3d& seed,
                           int max_iter=25) {
  if(points.size()<8 || radius<=0 || !seed.allFinite()) throw std::invalid_argument("sphere input");
  SphereFit output;output.center=seed;
  for(int iteration=0;iteration<max_iter;++iteration){
    Eigen::Matrix3d H=Eigen::Matrix3d::Zero();
    Eigen::Vector3d g=Eigen::Vector3d::Zero();
    for(const auto& p:points){
      if(!p.allFinite()) throw std::invalid_argument("nan point");
      Eigen::Vector3d d=output.center-p;
      double length=d.norm();
      if(length<1e-8)continue;
      double r=length-radius;
      double w=std::min(1.0,0.015/std::max(std::abs(r),1e-12));
      Eigen::Vector3d j=d/length;
      H+=w*j*j.transpose();
      g+=w*j*r;
    }
    Eigen::Vector3d step=(H+1e-6*Eigen::Matrix3d::Identity()).ldlt().solve(g);
    for(int i=0;i<3;++i) step[i]=std::max(-0.1,std::min(0.1,step[i]));
    output.center-=step;
    if(step.norm()<1e-7) break;
  }
  Eigen::Matrix3d JtJ=Eigen::Matrix3d::Zero();
  double sq=0;
  for(const auto& p:points){
    Eigen::Vector3d d=output.center-p;
    double length=d.norm();
    double r=length-radius;
    sq+=r*r;
    if(length>1e-8) JtJ+=(d/length)*(d/length).transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(JtJ);
  output.residual_rmse=std::sqrt(sq/points.size());
  auto ev=eig.eigenvalues();
  output.condition=std::sqrt(ev[2]/std::max(ev[0],1e-12));
  output.valid=output.condition<100 && output.residual_rmse<0.03;
  return output;
}
} // namespace nvwa::geometry::geometry

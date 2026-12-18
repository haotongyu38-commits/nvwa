#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <random>
#include <stdexcept>
#include <vector>

namespace nvwa {
struct PlaneFit {
  Eigen::Vector3d normal=Eigen::Vector3d::UnitZ();
  double offset=0;
  std::vector<size_t> inliers;
  double rmse=std::numeric_limits<double>::infinity();
};
struct SpatialLine {
  Eigen::Vector3d point=Eigen::Vector3d::Zero();
  Eigen::Vector3d direction=Eigen::Vector3d::UnitX();
};
inline double signedDistance(const PlaneFit& plane,const Eigen::Vector3d& p){
  return plane.normal.dot(p)+plane.offset;
}
inline std::optional<PlaneFit> ransacPlane(
    const std::vector<Eigen::Vector3d>& points,
    double threshold_m=0.005,size_t min_inliers=50,int iterations=300,
    unsigned seed=42) {
  if(points.size()<3 || threshold_m<=0 || iterations<1)return std::nullopt;
  std::mt19937 gen(seed);
  std::uniform_int_distribution<size_t> distribution(0,points.size()-1);
  std::vector<size_t> best;
  for(int trial=0;trial<iterations;++trial){
    const size_t a=distribution(gen),b=distribution(gen),c=distribution(gen);
    if(a==b||a==c||b==c)continue;
    const auto& p=points[a];const auto& q=points[b];const auto& r=points[c];
    if(!p.allFinite()||!q.allFinite()||!r.allFinite())continue;
    Eigen::Vector3d n=(q-p).cross(r-p);
    const double length=n.norm();
    if(length<1e-10)continue;
    n/=length;
    const double d=-n.dot(p);
    std::vector<size_t> selected;
    for(size_t i=0;i<points.size();++i)
      if(points[i].allFinite() && std::abs(n.dot(points[i])+d)<=threshold_m)
        selected.push_back(i);
    if(selected.size()>best.size())best=std::move(selected);
  }
  if(best.size()<std::max<size_t>(3,min_inliers))return std::nullopt;
  Eigen::Vector3d centroid=Eigen::Vector3d::Zero();
  for(auto i:best)centroid+=points[i];
  centroid/=double(best.size());
  Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
  for(auto i:best) {
    const auto delta=points[i]-centroid;
    cov+=delta*delta.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(cov);
  if(eigen.info()!=Eigen::Success || eigen.eigenvalues()[1]<1e-10)
    return std::nullopt;
  PlaneFit result;
  result.normal=eigen.eigenvectors().col(0);
  result.offset=-result.normal.dot(centroid);
  double sq=0;
  for(auto i:best) {
    auto d=signedDistance(result,points[i]);
    sq+=d*d;
  }
  result.rmse=std::sqrt(sq/best.size());
  result.inliers=std::move(best);
  return result;
}
// Reclassify the original cloud after least-squares plane refinement. A
// RANSAC hypothesis's inlier list becomes stale when its normal changes.
// Reusing it fragments one noisy face into several residual planes.
inline PlaneFit polishPlaneConsensus(const std::vector<Eigen::Vector3d>& points,
    PlaneFit plane,double threshold,size_t minimum){
  const auto original=plane;
  for(int iteration=0;iteration<3;++iteration){
    std::vector<size_t> selected;
    Eigen::Vector3d center=Eigen::Vector3d::Zero();
    for(size_t i=0;i<points.size();++i)if(points[i].allFinite()&&
        std::abs(signedDistance(plane,points[i]))<=threshold){
      selected.push_back(i);center+=points[i];
    }
    if(selected.size()<std::max<size_t>(3,minimum))break;
    center/=double(selected.size());Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();
    for(size_t i:selected){const Eigen::Vector3d delta=points[i]-center;covariance.noalias()+=delta*delta.transpose();}
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(covariance);
    if(eigen.info()!=Eigen::Success||eigen.eigenvalues()[1]<1e-10)break;
    Eigen::Vector3d normal=eigen.eigenvectors().col(0);
    if(normal.dot(plane.normal)<0.)normal=-normal;
    plane.normal=normal;plane.offset=-normal.dot(center);
  }
  std::vector<size_t> selected;double sum=0.;
  for(size_t i=0;i<points.size();++i)if(points[i].allFinite()){
    const double distance=signedDistance(plane,points[i]);
    if(std::abs(distance)<=threshold){selected.push_back(i);sum+=distance*distance;}
  }
  if(selected.size()>=std::max<size_t>(3,minimum)){
    plane.inliers=std::move(selected);plane.rmse=std::sqrt(sum/plane.inliers.size());
  }else return original;
  return plane;
}
inline std::vector<PlaneFit> extractPlanes(
    const std::vector<Eigen::Vector3d>& points,size_t max_planes=3,
    double threshold_m=0.005,size_t min_inliers=60,int iterations=300,bool polish=false) {
  std::vector<PlaneFit> planes;
  std::vector<Eigen::Vector3d> remaining=points;
  std::vector<size_t> indices(points.size());
  std::iota(indices.begin(),indices.end(),0);
  for(size_t k=0;k<max_planes && remaining.size()>=min_inliers;++k) {
    auto fit=ransacPlane(remaining,threshold_m,min_inliers,iterations,42+unsigned(k));
    if(!fit)break;
    if(polish)*fit=polishPlaneConsensus(remaining,*fit,threshold_m,min_inliers);
    std::vector<bool> accepted(remaining.size(),false);
    for(const auto idx:fit->inliers)accepted[idx]=true;
    for(auto& idx:fit->inliers)idx=indices[idx];
    planes.push_back(*fit);
    std::vector<Eigen::Vector3d> next_points;
    std::vector<size_t> next_indices;
    for(size_t i=0;i<remaining.size();++i)if(!accepted[i]){
      next_points.push_back(remaining[i]);next_indices.push_back(indices[i]);
    }
    remaining=std::move(next_points);indices=std::move(next_indices);
  }
  return planes;
}
inline std::optional<SpatialLine> planeIntersection(
    const PlaneFit& a,const PlaneFit& b,double min_sine=0.05) {
  Eigen::Vector3d direction=a.normal.cross(b.normal);
  if(direction.norm()<min_sine)return std::nullopt;
  direction.normalize();
  Eigen::Matrix3d A;
  A.row(0)=a.normal.transpose();
  A.row(1)=b.normal.transpose();
  A.row(2)=direction.transpose();
  Eigen::Vector3d rhs(-a.offset,-b.offset,0.);
  Eigen::Vector3d p=A.colPivHouseholderQr().solve(rhs);
  if(!p.allFinite())return std::nullopt;
  return SpatialLine{p,direction};
}
inline std::optional<Eigen::Vector3d> intersectLines(
    const SpatialLine& a,const SpatialLine& b,double tolerance_m=0.01,
    double min_sine=0.05){
  const auto u=a.direction.normalized(),v=b.direction.normalized();
  if(u.cross(v).norm()<min_sine)return std::nullopt;
  Eigen::Matrix<double,3,2> A;
  A.col(0)=u;A.col(1)=-v;
  const Eigen::Vector2d t=A.colPivHouseholderQr().solve(b.point-a.point);
  const Eigen::Vector3d pa=a.point+t[0]*u;
  const Eigen::Vector3d pb=b.point+t[1]*v;
  if((pa-pb).norm()>tolerance_m)return std::nullopt;
  return (pa+pb)/2.0;
}
} // namespace nvwa

#pragma once
#include <nvwa_common/physical_cad.hpp>

namespace nvwa::b131 {
// Retry a noisy distant square with a robust full-face plane. The measured
// outline is rigidly rotated about its center, never resized. Keep every
// original sample in the coverage denominator, including background.
inline std::optional<LocalCube> farFace(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& points,const Eigen::Vector3d& up){
  if(points.size()<160||m.outlines.empty())return {};
  const double z=medianDepth(points);
  if(!(z>=2.&&z<=3.5))return {};
  const double band=std::min(.024,1.5*rangeDepthBand(z));
  MeasuredCuboid refined;
  for(auto f:m.outlines){
    if(!supportedFace(f))continue;
    const Eigen::Vector3d x=f.corners[1]-f.corners[0],y=f.corners[3]-f.corners[0];
    if(x.norm()<.325||x.norm()>.395||y.norm()<.325||y.norm()>.395||
       std::abs(x.normalized().dot(y.normalized()))>.10)continue;
    const auto c=faceCenter(f);
    const Eigen::Vector3d n=x.cross(y).normalized();
    if(!n.allFinite()||std::abs(n.dot(c.normalized()))<.80)continue;
    Eigen::Vector3d sum=Eigen::Vector3d::Zero();
    Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
    size_t hits=0,core=0;
    for(const auto& p:points){
      const Eigen::Vector3d d=p-c;
      double r=std::abs(d.dot(n));
      if(!d.allFinite()||r>2*band)continue;
      if(r<=.018)++core;
      ++hits;sum+=d;cov.noalias()+=d*d.transpose();
    }
    if(hits<.90*points.size()||core<.55*points.size())continue;
    sum/=double(hits);cov/=double(hits);cov-=sum*sum.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
    if(eig.info()!=Eigen::Success||eig.eigenvalues()[1]<.004||
       eig.eigenvalues()[0]>.020*.020)continue;
    Eigen::Vector3d normal=eig.eigenvectors().col(0);
    if(normal.dot(n)<0)normal=-normal;
    if(normal.dot(n)<.9962||std::abs(normal.dot(sum))>.010)continue;
    const auto turn=Eigen::Quaterniond::FromTwoVectors(n,normal);
    for(auto& pt:f.corners)pt=c+normal*normal.dot(sum)+turn*(pt-c);
    refined.outlines.push_back(f);
  }
  return fitLocalCube(refined,points,.35,false,up,band);
}
} // namespace nvwa::b131

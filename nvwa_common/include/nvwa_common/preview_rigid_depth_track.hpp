#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>
namespace nvwa {
// Current depth only, prior-initialized point-to-plane tracking. The
// nominal cube is rigid. Unobservable directions are regularized toward
// the prior, not invented from a single plane. Preview-only until tested.
struct RigidDepthTrack { LocalCube cube; double rms_mm=0.,raw_rms_mm=0.; size_t support=0; };
inline std::optional<RigidDepthTrack> trackRigidDepth(const LocalCube& prior,
    const LocalCube& raw,const std::vector<Eigen::Vector3d>& points){
  if(points.size()<80||points.size()>1600||raw.inferred||prior.inferred||
     std::abs(prior.edge-raw.edge)>.001||raw.coverage<.78||
     !raw.center.allFinite()||!prior.center.allFinite()||!raw.axes.allFinite()||!prior.axes.allFinite()||
     (raw.center-prior.center).norm()>.055)return std::nullopt;
  const double half=raw.edge*.5;
  struct Hit{Eigen::Vector3d p;int k;double sign;};
  std::vector<Hit> hits;hits.reserve(points.size());
  // Select correspondences using the current independently supported fit,
  // in the aligned prior basis. Exclude edges and grazing/back surfaces.
  for(const auto& p:points){
    if(!p.allFinite())continue;
    const Eigen::Vector3d v=raw.axes.transpose()*(p-raw.center);
    Eigen::Index k=0;v.cwiseAbs().maxCoeff(&k);
    const double sign=v[k]>=0.?1.:-1.;
    const Eigen::Vector3d n=sign*raw.axes.col(k),fc=raw.center+half*n;
    if(fc.norm()<.1||n.dot(fc.normalized())>-.25||
       std::abs(sign*v[k]-half)>.015||std::abs(v[(k+1)%3])>half-.008||
       std::abs(v[(k+2)%3])>half-.008)continue;
    hits.push_back({p,int(k),sign});
  }
  if(hits.size()<60||hits.size()<points.size()*.35)return std::nullopt;
  auto rms=[&](const LocalCube& c){
    double s=0.;for(const auto& h:hits){
      const double d=h.sign*c.axes.col(h.k).dot(h.p-c.center)-half;s+=d*d;
    }
    return std::sqrt(s/hits.size());
  };
  const double raw_rms=rms(raw);
  LocalCube q=prior;q.coverage=raw.coverage;
  if(!std::isfinite(raw_rms)||rms(q)>.035)return std::nullopt;
  using M=Eigen::Matrix<double,6,6>;using V=Eigen::Matrix<double,6,1>;
  for(int iter=0;iter<3;++iter){
    M H=M::Zero();V g=V::Zero();
    for(const auto& h:hits){
      const Eigen::Vector3d n=h.sign*q.axes.col(h.k),v=h.p-q.center;
      const double residual=n.dot(v)-half;
      const double w=std::min(1.,.006/std::max(1e-9,std::abs(residual)));
      V J;J.head<3>()=-n;J.tail<3>()=n.cross(v);
      H.noalias()+=w*J*J.transpose();g.noalias()+=w*J*residual;
    }
    // An explicit weak prior for unobservable components, in SI units.
    for(int k=0;k<3;++k)H(k,k)+=.025*hits.size();
    for(int k=3;k<6;++k)H(k,k)+=.025*hits.size()*half*half;
    const Eigen::LDLT<M> ldlt(H);if(ldlt.info()!=Eigen::Success)return std::nullopt;
    V step=ldlt.solve(-g);if(!step.allFinite())return std::nullopt;
    const double dt=step.head<3>().norm(),dr=step.tail<3>().norm();
    if(dt>.012)step.head<3>()*=.012/dt;
    if(dr>.055)step.tail<3>()*=.055/dr;
    q.center+=step.head<3>();
    const Eigen::Vector3d a=step.tail<3>();
    if(a.norm()>1e-10)q.axes=Eigen::AngleAxisd(a.norm(),a.normalized()).toRotationMatrix()*q.axes;
    if(step.norm()<1e-5)break;
  }
  const double after=rms(q);
  if(!std::isfinite(after)||after>raw_rms+.0015||after>.012||
     (q.center-raw.center).norm()>.018||
     Eigen::AngleAxisd(q.axes.transpose()*raw.axes).angle()>.10)return std::nullopt;
  // Independent full current cloud coverage; never use prior points.
  size_t good=0;
  for(const auto& p:points)if(p.allFinite()){
    const auto a=(q.axes.transpose()*(p-q.center)).cwiseAbs().eval();
    if(a.maxCoeff()<=half+.025&&std::abs(a.maxCoeff()-half)<=.018)++good;
  }
  const double coverage=double(good)/points.size();
  if(coverage<.78||coverage+.03<raw.coverage)return std::nullopt;
  q.coverage=coverage;
  return RigidDepthTrack{q,1000.*after,1000.*raw_rms,hits.size()};
}
}

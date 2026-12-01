#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <algorithm>
#include <limits>
#include <string>
namespace nvwa {
// A current-frame hypothesis, NOT an independently measured LocalCube.
// The middle layer constrains the orientation and contact height; the
// missing base must supply independent side-plane support. The uncertainty
// below is a conditional translation interval, not a calibrated covariance.
struct OccludedBasePreview {
  std::optional<LocalCube> candidate;
  std::string reason="NOT_RUN";
  double rms_mm=-1.,coverage=0.,center_interval_mm=-1.,plane_rms_mm=-1.;
  size_t planes=0,points=0;
};
inline OccludedBasePreview previewOccludedBase(const LocalCube& middle,
    const std::vector<Eigen::Vector3d>& cloud,const MeasuredCuboid& measured,
    const Eigen::Vector3d& up){
  OccludedBasePreview out;out.points=cloud.size();
  const auto fail=[&](const char* why){out.reason=why;return out;};
  if(middle.inferred||middle.coverage<.78||std::abs(middle.edge-.35)>.001||
     !middle.center.allFinite()||!middle.axes.allFinite()||
     !(middle.axes.transpose()*middle.axes).isApprox(Eigen::Matrix3d::Identity(),1e-5)||
     std::abs(middle.axes.determinant()-1.)>1e-5||!up.allFinite()||
     std::abs(up.norm()-1.)>1e-5||cloud.size()<80||cloud.size()>1600)
    return fail("INVALID_INPUT");
  int vertical=0;
  for(int k=1;k<3;++k)if(std::abs(middle.axes.col(k).dot(up))>
    std::abs(middle.axes.col(vertical).dot(up)))vertical=k;
  if(std::abs(middle.axes.col(vertical).dot(up))<.9659)return fail("MIDDLE_NOT_UPRIGHT");
  Eigen::Vector3d axis=middle.axes.col(vertical);if(axis.dot(up)<0.)axis=-axis;
  const Eigen::Vector3d seed=middle.center-.35*axis;
  constexpr double h=.175;
  // Two distinct camera-facing side planes. No fitting a nominal plane
  // through an occluder, no history, and no completion from color alone.
  Eigen::Vector3d low=Eigen::Vector3d::Constant(-.085),high=Eigen::Vector3d::Constant(.085);
  low[vertical]=-.045;high[vertical]=.045;
  std::array<bool,3> constrained{};
  std::array<Eigen::Vector3d,3> normals;
  double worst_plane=0.;
  for(const auto& p:measured.planes){
    if(p.inliers.size()<40||!std::isfinite(p.rmse)||p.rmse>.006||
       !p.normal.allFinite()||std::abs(p.normal.norm()-1.)>1e-5)continue;
    int k=0;for(int j=1;j<3;++j)if(std::abs(p.normal.dot(middle.axes.col(j)))>
      std::abs(p.normal.dot(middle.axes.col(k))))k=j;
    if(k==vertical||std::abs(p.normal.dot(middle.axes.col(k)))<.996194698)continue;
    Eigen::Vector3d centroid=Eigen::Vector3d::Zero();size_t count=0;
    Eigen::Vector3d mn=Eigen::Vector3d::Constant(INFINITY),mx=-mn;
    for(size_t i:p.inliers)if(i<cloud.size()&&cloud[i].allFinite()){
      centroid+=cloud[i];++count;
      const Eigen::Vector3d local=middle.axes.transpose()*(cloud[i]-seed);
      mn=mn.cwiseMin(local);mx=mx.cwiseMax(local);
    }
    if(count<40)continue;centroid/=double(count);
    if(centroid.norm()<.15)continue;
    int transverse=3-k-vertical;
    if(mx[vertical]-mn[vertical]<.06||mx[transverse]-mn[transverse]<.10)continue;
    Eigen::Vector3d outward=p.normal;
    if(outward.dot(centroid)>0.)outward=-outward;
    if(-outward.dot(centroid.normalized())<.20)continue;
    const double sign=outward.dot(middle.axes.col(k))>0.?1.:-1.;
    const double coordinate=middle.axes.col(k).dot(centroid-seed)-sign*h;
    // Account for measured normal vs the middle's axis over the nominal
    // face extent. This is a conservative conditional interval, not RMSE
    // of unseen vertices.
    const double angular=std::sqrt(std::max(0.,1.-std::pow(outward.dot(middle.axes.col(k)),2)));
    const double err=std::max(.006,2.*p.rmse)+.35*angular;
    low[k]=std::max(low[k],coordinate-err);high[k]=std::min(high[k],coordinate+err);
    if(constrained[k]&&low[k]>high[k])return fail("CONFLICTING_PLANES");
    constrained[k]=true;normals[k]=outward;worst_plane=std::max(worst_plane,p.rmse);
  }
  for(int k=0;k<3;++k)if(constrained[k])++out.planes;
  out.plane_rms_mm=1000.*worst_plane;
  if(out.planes!=2)return fail("NO_TWO_SIDE_PLANES");
  const int u=(vertical+1)%3,v=(vertical+2)%3;
  if(std::abs(normals[u].dot(normals[v]))>.10)return fail("NON_ORTHOGONAL_PLANES");
  // Independently supported upper edge of the partial base. An arbitrary
  // horizontal occlusion boundary does not qualify as a contact edge:
  // require it to lie near the current measured middle's bottom face.
  bool edge_supported=false;
  for(const auto& f:measured.outlines){
    if(f.plane_index>=measured.planes.size())continue;
    const auto& p=measured.planes[f.plane_index];
    if(p.inliers.size()<50||!std::isfinite(p.rmse)||p.rmse>.006||
       std::abs(p.normal.dot(axis))>.15)continue;
    for(int k=0;k<4;++k){
      if(!f.side_supported[k])continue;
      const auto& a=f.corners[k];const auto& b=f.corners[(k+1)%4];
      const Eigen::Vector3d delta=b-a;
      if(!a.allFinite()||!b.allFinite()||delta.norm()<.10||
         std::abs(delta.normalized().dot(axis))>.10)continue;
      const double pa=axis.dot(a-middle.center)+h,pb=axis.dot(b-middle.center)+h;
      if(std::abs(pa)>.018||std::abs(pb)>.018)continue;
      const double z=middle.axes.col(vertical).dot((a+b)*.5-seed)-axis.dot(middle.axes.col(vertical))*h;
      low[vertical]=std::max(low[vertical],z-.012);high[vertical]=std::min(high[vertical],z+.012);
      edge_supported=true;
    }
  }
  if(!edge_supported)return fail("NO_SUPPORTED_CONTACT_EDGE");
  if((high-low).minCoeff()<0.)return fail("INCONSISTENT_INTERVAL");
  out.center_interval_mm=1000.*(high-low).norm();
  if((high-low).maxCoeff()>.030)return fail("AMBIGUOUS_TRANSLATION");
  LocalCube q=middle;q.center=seed+middle.axes*((low+high)*.5);q.inferred=true;
  size_t good=0;double sq=0.;
  for(const auto& p:cloud){
    if(!p.allFinite())return fail("INVALID_CLOUD");
    const Eigen::Vector3d a=(q.axes.transpose()*(p-q.center)).cwiseAbs();
    const double dist=std::abs(a.maxCoeff()-h);
    if(dist<=.012&&a.maxCoeff()<=h+.018){++good;sq+=dist*dist;}
  }
  out.coverage=double(good)/cloud.size();q.coverage=out.coverage;
  out.rms_mm=good?1000.*std::sqrt(sq/good):-1.;
  if(out.coverage<.85||out.rms_mm<0.||out.rms_mm>6.)return fail("CLOUD_RESIDUAL");
  if(!measurePreviewLayerContact(q,middle,up).within_limits)return fail("CONTACT_REJECTED");
  out.candidate=q;out.reason="CONDITIONAL_CANDIDATE";return out;
}
} // namespace nvwa

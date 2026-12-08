#pragma once
#include <nvwa_common/b128_metric_rect.hpp>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace nvwa {
// W0: observe the EXISTING disjoint sequential RANSAC assignment.
// Groups 0,1,2 = original plane indices; group 3 = unassigned points.
// No extra RANSAC, no new plane constraints, no removal of any point,
// no output hypothesis. Shares always use the whole original ROI cloud.
struct B129SurfaceAudit {
  size_t n=0,total=0;
  std::array<size_t,4> counts{},foreign{};
  // Pair order 01,02,12. NaN = unavailable, not a zero length/angle.
  std::array<double,3> angles{},edge_mm{};
  // Nearest cube face bins -x,+x,-y,+y,-z,+z in candidate-local axes.
  std::array<size_t,6> foreign_face{};
  // Candidate normal points toward camera. Positive/negative local-z half.
  std::array<size_t,2> foreign_front_back{};
  bool ownership_valid=true,volume_available=false;
  double foreign_total=std::numeric_limits<double>::quiet_NaN();
};
inline B129SurfaceAudit b129SurfaceAudit(const MeasuredCuboid& measured,
    const std::vector<Eigen::Vector3d>& cloud,const B128MetricRect& metric){
  B129SurfaceAudit out;out.total=cloud.size();
  const double missing=std::numeric_limits<double>::quiet_NaN();
  out.angles.fill(missing);out.edge_mm.fill(missing);
  out.n=std::min<size_t>(3,measured.planes.size());
  if(measured.planes.size()>3)out.ownership_valid=false;
  std::vector<unsigned char> owners(cloud.size(),3);
  for(size_t i=0;i<out.n;++i)for(size_t k:measured.planes[i].inliers){
    if(k>=cloud.size()||owners[k]!=3){out.ownership_valid=false;continue;}
    owners[k]=static_cast<unsigned char>(i);
  }
  for(auto k:owners)++out.counts[k];
  const std::array<std::array<size_t,2>,3> pairs{{{{0,1}},{{0,2}},{{1,2}}}};
  for(size_t k=0;k<pairs.size();++k){
    const auto i=pairs[k][0],j=pairs[k][1];
    if(j>=out.n)continue;
    const auto& a=measured.planes[i].normal;const auto& b=measured.planes[j].normal;
    if(a.allFinite()&&b.allFinite()&&a.norm()>1e-9&&b.norm()>1e-9)
      out.angles[k]=std::acos(std::clamp(std::abs(a.dot(b)/(a.norm()*b.norm())),0.,1.))*180./3.14159265358979323846;
    // Use only already-supported measured seams, not infinite plane lines.
    for(const auto& e:measured.edges)if((e.first==i&&e.second==j)||(e.first==j&&e.second==i)){
      const double length=e.length()*1000.;
      if(std::isfinite(length)&&(!std::isfinite(out.edge_mm[k])||length>out.edge_mm[k]))out.edge_mm[k]=length;
    }
  }
  if(!metric.audit_volume||!out.ownership_valid||cloud.empty()||
     !std::isfinite(metric.audit_band)||metric.audit_band<=0.)return out;
  const auto& q=*metric.audit_volume;
  if(!q.center.allFinite()||!q.axes.allFinite()||!std::isfinite(q.edge)||q.edge<=0.)return out;
  const double cutoff=q.edge*.5-.5*metric.audit_band;
  if(cutoff<=0.)return out;
  size_t total_foreign=0;
  for(size_t i=0;i<cloud.size();++i){
    if(!cloud[i].allFinite())return out;
    const Eigen::Vector3d local=q.axes.transpose()*(cloud[i]-q.center);
    const Eigen::Vector3d absolute=local.cwiseAbs();
    // EXACT predicate used by existing full-ROI gate. Grouping is diagnostic.
    if(absolute.maxCoeff()<cutoff){
      ++out.foreign[owners[i]];++total_foreign;
      Eigen::Index axis=0;absolute.maxCoeff(&axis);
      ++out.foreign_face[size_t(axis)*2+(local[axis]>=0.?1:0)];
      ++out.foreign_front_back[local.z()>=0.?0:1];
    }
  }
  out.volume_available=true;out.foreign_total=double(total_foreign)/cloud.size();
  return out;
}
} // namespace nvwa

#pragma once
#include <nvwa_common/plane_geometry.hpp>
#include <array>
#include <string>

namespace nvwa {
// Class-independent measured support. Endpoints are NOT claimed as CAD corners.
struct MeasuredEdge {
  Eigen::Vector3d a,b;
  size_t first=0,second=0;
  double length() const {return (b-a).norm();}
};
struct MeasuredCuboid {
  std::vector<MeasuredEdge> edges;
  std::vector<Eigen::Vector3d> corners;
  size_t plane_count=0;
  double longest_m=0.;
  bool exceeds_top=false;
};
// Bounded RANSAC; two perpendicular, independently supported faces are enough
// for a measured edge. No class-dependent CAD dimensions enter the fit.
inline MeasuredCuboid measureVisibleEdges(const std::vector<Eigen::Vector3d>& points){
  MeasuredCuboid out;
  if(points.size()<80||points.size()>1600)return out;
  const auto planes=extractPlanes(points,3,.006,40);
  out.plane_count=planes.size();
  for(size_t i=0;i<planes.size();++i)for(size_t j=i+1;j<planes.size();++j){
    const auto& a=planes[i];const auto& b=planes[j];
    if(a.rmse>.006||b.rmse>.006||std::abs(a.normal.dot(b.normal))>.15)continue;
    auto line=planeIntersection(a,b,.9);if(!line)continue;
    // The two faces must both support the intersection nearby, and over
    // a common interval. Quantiles reduce the influence of isolated outliers.
    auto support=[&](const PlaneFit& p){
      std::vector<double> t;
      for(size_t k:p.inliers){
        const auto d=points[k]-line->point;
        const double q=d.dot(line->direction);
        if((d-q*line->direction).norm()<=.035)t.push_back(q);
      }
      std::sort(t.begin(),t.end());return t;
    };
    auto u=support(a),v=support(b);
    if(u.size()<8||v.size()<8)continue;
    const double lo=std::max(u[u.size()/20],v[v.size()/20]);
    const double hi=std::min(u[u.size()-1-u.size()/20],v[v.size()-1-v.size()/20]);
    if(hi-lo<.04)continue;
    // Require support on both faces throughout the interval, not just endpoints.
    auto covered=[&](const std::vector<double>& ts){
      std::array<bool,5> bins{};
      for(double x:ts)if(x>=lo&&x<=hi)
        bins[std::min(4,int((x-lo)/(hi-lo)*5))]=true;
      return std::all_of(bins.begin(),bins.end(),[](bool x){return x;});
    };
    if(!covered(u)||!covered(v))continue;
    out.edges.push_back({line->point+lo*line->direction,line->point+hi*line->direction,i,j});
    out.longest_m=std::max(out.longest_m,hi-lo);
  }
  // Conservative diagnostic threshold: observed support > 240 mm is
  // inconsistent with a 200 mm cube IF mask/planes belong to one cuboid.
  // Very long spans can mean merged instances/background; do not classify.
  out.exceeds_top=out.longest_m>.24&&out.longest_m<=.40;
  for(size_t i=0;i<planes.size();++i)for(size_t j=i+1;j<planes.size();++j)
    for(size_t k=j+1;k<planes.size();++k){
      const auto& a=planes[i];const auto& b=planes[j];const auto& c=planes[k];
      if(std::abs(a.normal.dot(b.normal))>.15||std::abs(a.normal.dot(c.normal))>.15||
         std::abs(b.normal.dot(c.normal))>.15||a.rmse>.006||b.rmse>.006||c.rmse>.006)continue;
      auto ab=planeIntersection(a,b,.9),ac=planeIntersection(a,c,.9);
      if(!ab||!ac)continue;
      auto p=intersectLines(*ab,*ac,.008,.9);
      if(!p||!p->allFinite()||p->z()<=.1||std::abs(signedDistance(c,*p))>.008)continue;
      bool near=true;
      for(size_t f:{i,j,k}){
        size_t n=0;
        for(size_t q:planes[f].inliers)if((points[q]-*p).norm()<.055)++n;
        if(n<3)near=false;
      }
      if(near)out.corners.push_back(*p);
    }
  return out;
}
} // namespace nvwa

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
// Rectangular face boundary estimates, not intersections of measured planes.
struct FaceOutline {
  std::array<Eigen::Vector3d,4> corners;
  std::array<bool,4> side_supported{};
  std::array<bool,4> corner_supported{};
};
struct MeasuredCuboid {
  std::vector<MeasuredEdge> edges;
  std::vector<Eigen::Vector3d> corners;
  std::vector<FaceOutline> outlines;
  size_t plane_count=0;
  double longest_m=0.;
  bool exceeds_top=false;
};
// Estimate visible planar boundary in metric plane coordinates. A neighboring
// perpendicular plane provides a direction when available; otherwise search
// rectangle orientations. The boundary must have actual nearby support along
// every drawn side. Occlusion can still produce a rectangular subset: never
// use these estimates alone to certify dimensions or physical corner identity.
inline std::optional<FaceOutline> fitVisibleOutline(
    const std::vector<Eigen::Vector3d>& points,const std::vector<PlaneFit>& planes,size_t index) {
  const auto& p=planes[index];
  if(p.inliers.size()<50||p.rmse>.006)return std::nullopt;
  const Eigen::Vector3d origin=points[p.inliers.front()]-
    signedDistance(p,points[p.inliers.front()])*p.normal;
  Eigen::Vector3d u=p.normal.unitOrthogonal(),v=p.normal.cross(u).normalized();
  bool anchored=false;
  for(size_t j=0;j<planes.size();++j)if(j!=index&&planes[j].rmse<=.006&&
    std::abs(p.normal.dot(planes[j].normal))<.15){
    u=p.normal.cross(planes[j].normal).normalized();v=p.normal.cross(u).normalized();
    anchored=true;break;
  }
  std::vector<Eigen::Vector2d> xy;
  xy.reserve(p.inliers.size());
  for(size_t j:p.inliers){const auto q=points[j]-origin;xy.emplace_back(q.dot(u),q.dot(v));}
  double best=std::numeric_limits<double>::infinity(),angle=0.;
  // Bounded search, 2-degree step; no CAD-size prior.
  for(int a=0;a<(anchored?1:45);++a){
    const double t=a*3.141592653589793/90.,co=std::cos(t),si=std::sin(t);
    double x0=INFINITY,x1=-INFINITY,y0=INFINITY,y1=-INFINITY;
    for(const auto& q:xy){
      const double x=co*q.x()+si*q.y(),y=-si*q.x()+co*q.y();
      x0=std::min(x0,x);x1=std::max(x1,x);y0=std::min(y0,y);y1=std::max(y1,y);
    }
    const double area=(x1-x0)*(y1-y0);
    if(area<best){best=area;angle=t;}
  }
  const double co=std::cos(angle),si=std::sin(angle);
  const Eigen::Vector3d ax=co*u+si*v,ay=-si*u+co*v;
  std::vector<double> xs,ys;
  for(auto& q:xy){const double x=co*q.x()+si*q.y(),y=-si*q.x()+co*q.y();
    q=Eigen::Vector2d(x,y);xs.push_back(x);ys.push_back(y);}
  std::sort(xs.begin(),xs.end());std::sort(ys.begin(),ys.end());
  const size_t trim=xs.size()/100;
  const double x0=xs[trim],x1=xs[xs.size()-1-trim],y0=ys[trim],y1=ys[ys.size()-1-trim];
  const double w=x1-x0,h=y1-y0;
  if(w<.045||h<.045||w>.8||h>.8)return std::nullopt;
  const double tol=std::clamp(std::min(w,h)*.09,.008,.022);
  const std::array<Eigen::Vector2d,4> q{{{x0,y0},{x1,y0},{x1,y1},{x0,y1}}};
  FaceOutline result;
  for(size_t i=0;i<4;++i){
    result.corners[i]=origin+q[i].x()*ax+q[i].y()*ay;
    const Eigen::Vector2d a=q[i],d=q[(i+1)%4]-a;
    std::array<bool,5> bins{};
    for(const auto& z:xy){
      const double t=(z-a).dot(d)/d.squaredNorm();
      if(t>=0&&t<=1&&(z-a-t*d).norm()<=tol)
        bins[std::min(4,int(t*5))]=true;
    }
    result.side_supported[i]=std::count(bins.begin(),bins.end(),true)>=4;
  }
  for(size_t i=0;i<4;++i){
    size_t near=0;for(const auto& z:xy)if((z-q[i]).norm()<=2*tol)++near;
    result.corner_supported[i]=near>=2&&result.side_supported[i]&&result.side_supported[(i+3)%4];
  }
  if(std::count(result.side_supported.begin(),result.side_supported.end(),true)<2)return std::nullopt;
  return result;
}
// Bounded RANSAC; two perpendicular, independently supported faces are enough
// for a measured edge. No class-dependent CAD dimensions enter the fit.
inline MeasuredCuboid measureVisibleEdges(const std::vector<Eigen::Vector3d>& points){
  MeasuredCuboid out;
  if(points.size()<80||points.size()>1600)return out;
  const auto planes=extractPlanes(points,3,.006,40,120);
  out.plane_count=planes.size();
  for(size_t i=0;i<planes.size();++i)
    if(auto outline=fitVisibleOutline(points,planes,i))out.outlines.push_back(*outline);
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
    // Less aggressive trimming: both faces and all support bins still
    // constrain the segment. It remains a supported span, not a full edge.
    const double lo=std::max(u[u.size()/50],v[v.size()/50]);
    const double hi=std::min(u[u.size()-1-u.size()/50],v[v.size()-1-v.size()/50]);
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

#pragma once
#include <nvwa_common/plane_geometry.hpp>
#include <nvwa_common/range_noise.hpp>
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
  size_t plane_index=0;
  // Raw extrema and legacy quantile extent are diagnostic, not CAD truth.
  double untrimmed_width_m=0.,untrimmed_height_m=0.;
  double quantile_width_m=0.,quantile_height_m=0.;
  // x-min, x-max, y-min, y-max; true only for a recovered supported tail.
  std::array<bool,4> recovered_tail{};
  // Diagnostic raw projected extrema, never used by fitting or certification.
  std::array<Eigen::Vector3d,4> raw_extent_corners{};
};
struct MeasuredCuboid {
  std::vector<MeasuredEdge> edges;
  std::vector<Eigen::Vector3d> corners;
  std::vector<FaceOutline> outlines;
  // Two-face boundary intersections are estimates, NOT triple-plane corners.
  std::vector<Eigen::Vector3d> edge_corners;
  size_t orthogonal_triples=0;
  size_t plane_count=0;
  double longest_m=0.;
  bool exceeds_top=false;
  // Dominant single visible plane for front-face RGB-D fallback; indices refer to the same cloud.
  std::optional<PlaneFit> single_face;
  std::vector<PlaneFit> planes; // indices into the same current cloud
};
// A fixed percentile can remove real planar boundaries when perspective
// and sparse depth sampling distribute points unevenly. Recover only a
// measured tail supported across >=4 of 5 tangential bins in a narrow
// metric strip. Otherwise retain the original quantile (outlier protection).
// No nominal edge size, extrapolation, or relaxed CAD tolerance.
inline double recoverSupportedOutlineTail(
    const std::vector<Eigen::Vector2d>& xy,const std::vector<double>& sorted,
    size_t trim,int axis,bool high,double tangent_lo,double tangent_hi,
    bool& recovered) {
  recovered=false;
  const size_t count=sorted.size();
  const double baseline=sorted[high?count-1-trim:trim];
  const double span=tangent_hi-tangent_lo;
  if(trim==0||span<.045)return baseline;
  constexpr double strip_m=.003;
  // Search from the actual extreme inwards; never return a value outside
  // the observed samples. At most 1% of the bounded cloud is examined.
  for(size_t k=0;k<trim;++k){
    const double candidate=sorted[high?count-1-k:k];
    if(candidate==baseline)break;
    std::array<bool,5> bins{};
    for(const auto& p:xy){
      if(std::abs(p[axis]-candidate)>strip_m)continue;
      const double t=(p[1-axis]-tangent_lo)/span;
      if(t>=0.&&t<=1.)bins[std::min(4,int(t*5))]=true;
    }
    if(std::count(bins.begin(),bins.end(),true)>=4){
      recovered=true;return candidate;
    }
  }
  return baseline;
}
// Estimate visible planar boundary in metric plane coordinates. A neighboring
// perpendicular plane provides a direction when available; otherwise search
// rectangle orientations. The boundary must have actual nearby support along
// every drawn side. Occlusion can still produce a rectangular subset: never
// use these estimates alone to certify dimensions or physical corner identity.
inline std::optional<FaceOutline> fitVisibleOutline(
    const std::vector<Eigen::Vector3d>& points,const std::vector<PlaneFit>& planes,size_t index,
    double noise_band=-1.) {
  const auto& p=planes[index];
  // Noise tolerances follow the measured range; the predicates below do not.
  if(!(noise_band>0.))noise_band=rangeDepthBand(medianDepth(points));
  const double rms_limit=rangePlaneRmsFromBand(noise_band);
  if(p.inliers.size()<50||p.rmse>rms_limit)return std::nullopt;
  const Eigen::Vector3d origin=points[p.inliers.front()]-
    signedDistance(p,points[p.inliers.front()])*p.normal;
  Eigen::Vector3d u=p.normal.unitOrthogonal(),v=p.normal.cross(u).normalized();
  bool anchored=false;
  for(size_t j=0;j<planes.size();++j)if(j!=index&&planes[j].rmse<=rms_limit&&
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
  const double qx0=xs[trim],qx1=xs[xs.size()-1-trim],qy0=ys[trim],qy1=ys[ys.size()-1-trim];
  FaceOutline result;result.plane_index=index;
  result.quantile_width_m=qx1-qx0;result.quantile_height_m=qy1-qy0;
  const double x0=recoverSupportedOutlineTail(xy,xs,trim,0,false,qy0,qy1,result.recovered_tail[0]);
  const double x1=recoverSupportedOutlineTail(xy,xs,trim,0,true,qy0,qy1,result.recovered_tail[1]);
  const double y0=recoverSupportedOutlineTail(xy,ys,trim,1,false,qx0,qx1,result.recovered_tail[2]);
  const double y1=recoverSupportedOutlineTail(xy,ys,trim,1,true,qx0,qx1,result.recovered_tail[3]);
  const double w=x1-x0,h=y1-y0;
  if(w<.045||h<.045||w>.8||h>.8)return std::nullopt;
  const double tol=rangeSupportWidth(noise_band,std::clamp(std::min(w,h)*.09,.008,.022));
  const std::array<Eigen::Vector2d,4> q{{{x0,y0},{x1,y0},{x1,y1},{x0,y1}}};
  result.untrimmed_width_m=xs.back()-xs.front();
  result.untrimmed_height_m=ys.back()-ys.front();
  result.raw_extent_corners={origin+xs.front()*ax+ys.front()*ay,
    origin+xs.back()*ax+ys.front()*ay,origin+xs.back()*ax+ys.back()*ay,
    origin+xs.front()*ax+ys.back()*ay};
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
inline MeasuredCuboid measureVisibleEdges(const std::vector<Eigen::Vector3d>& points,
    double noise_band=-1.,bool polish=false){
  MeasuredCuboid out;
  if(points.size()<80||points.size()>1600)return out;
  // Only the depth noise tolerances follow the measured range. The plane
  // count, the dominance fractions and every support predicate stay fixed, so
  // near-range acceptance is unchanged (the band is exactly 6 mm there).
  if(!(noise_band>0.))noise_band=rangeDepthBand(medianDepth(points));
  const double rms_limit=rangePlaneRmsFromBand(noise_band);
  const double seam_support=rangeSupportWidth(noise_band,.035);
  const auto planes=extractPlanes(points,3,noise_band,40,120,polish);
  out.plane_count=planes.size();
  out.planes=planes;
  // A small residual RANSAC patch is not an additional object face.
  // Keep all measured planes/edges intact; permit the existing bounded
  // frontal fallback if one plane really dominates the original cloud.
  if(!planes.empty()&&planes.front().inliers.size()>=80&&
     planes.front().inliers.size()>=.88*points.size()&&planes.front().rmse<=rms_limit)
    out.single_face=planes.front();
  else if(planes.size()==1&&planes.front().inliers.size()>=80&&
     planes.front().inliers.size()>=.80*points.size()&&planes.front().rmse<=rms_limit)
    out.single_face=planes.front();
  for(size_t i=0;i<planes.size();++i)
    if(auto outline=fitVisibleOutline(points,planes,i,noise_band))out.outlines.push_back(*outline);
  for(size_t i=0;i<planes.size();++i)for(size_t j=i+1;j<planes.size();++j){
    const auto& a=planes[i];const auto& b=planes[j];
    if(a.rmse>rms_limit||b.rmse>rms_limit||std::abs(a.normal.dot(b.normal))>.15)continue;
    auto line=planeIntersection(a,b,.9);if(!line)continue;
    // The two faces must both support the intersection nearby, and over
    // a common interval. Quantiles reduce the influence of isolated outliers.
    auto support=[&](const PlaneFit& p){
      std::vector<double> t;
      for(size_t k:p.inliers){
        const auto d=points[k]-line->point;
        const double q=d.dot(line->direction);
        if((d-q*line->direction).norm()<=seam_support)t.push_back(q);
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
    // Two supported face boundaries must independently agree near an end
    // of the measured seam. No extrapolation beyond the supported strip.
    const double corner_agree=rangeSupportWidth(noise_band,.025);
    for(const auto& fa:out.outlines)if(fa.plane_index==i)
      for(const auto& fb:out.outlines)if(fb.plane_index==j)
        for(size_t ca=0;ca<4;++ca)if(fa.corner_supported[ca])
          for(size_t cb=0;cb<4;++cb)if(fb.corner_supported[cb]){
            const Eigen::Vector3d pa=fa.corners[ca],pb=fb.corners[cb];
            if((pa-pb).norm()>corner_agree)continue;
            const Eigen::Vector3d mid=(pa+pb)*.5;
            const double q=(mid-line->point).dot(line->direction);
            const Eigen::Vector3d v=line->point+q*line->direction;
            if((mid-v).norm()>std::max(.018,noise_band)||
               std::min(std::abs(q-lo),std::abs(q-hi))>seam_support)continue;
            if((pa-v).norm()>corner_agree||(pb-v).norm()>corner_agree)continue;
            if(std::none_of(out.edge_corners.begin(),out.edge_corners.end(),
              [&](const auto& old){return (old-v).norm()<std::max(.02,noise_band);}))
              out.edge_corners.push_back(v);
          }
  }
  // Conservative diagnostic threshold: observed support > 240 mm is
  // inconsistent with a 200 mm cube IF mask/planes belong to one cuboid.
  // Very long spans can mean merged instances/background; do not classify.
  out.exceeds_top=out.longest_m>.24&&out.longest_m<=.40;
  for(size_t i=0;i<planes.size();++i)for(size_t j=i+1;j<planes.size();++j)
    for(size_t k=j+1;k<planes.size();++k){
      const auto& a=planes[i];const auto& b=planes[j];const auto& c=planes[k];
      if(std::abs(a.normal.dot(b.normal))>.15||std::abs(a.normal.dot(c.normal))>.15||
         std::abs(b.normal.dot(c.normal))>.15||
         a.rmse>rms_limit||b.rmse>rms_limit||c.rmse>rms_limit)continue;
      ++out.orthogonal_triples;
      Eigen::Matrix3d A;A.row(0)=a.normal.transpose();A.row(1)=b.normal.transpose();A.row(2)=c.normal.transpose();
      if(std::abs(A.determinant())<.85)continue;
      const Eigen::Vector3d rhs(-a.offset,-b.offset,-c.offset);
      const Eigen::Vector3d p=A.colPivHouseholderQr().solve(rhs);
      if(!p.allFinite()||p.z()<=.1||(A*p-rhs).norm()>std::max(.008,noise_band))continue;
      bool near=true;
      for(size_t f:{i,j,k}){
        size_t n=0;
        for(size_t q:planes[f].inliers)if((points[q]-p).norm()<.055)++n;
        if(n<3)near=false;
      }
      if(near)out.corners.push_back(p);
    }
  return out;
}
} // namespace nvwa

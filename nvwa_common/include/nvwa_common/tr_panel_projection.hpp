#pragma once
#include <Eigen/Dense>
#include <Eigen/LU>
#include <algorithm>
#include <cstddef>
#include <array>
#include <cmath>
#include <string>

namespace nvwa {
using TagImageQuad=std::array<Eigen::Vector2d,4>;
using PanelZoneLayout=std::array<TagImageQuad,4>;
struct TrPanelProjection {
  bool valid=false;
  std::string reason="INVALID_INPUT";
  PanelZoneLayout image_zones{};
};
inline double panelCross(const Eigen::Vector2d& a,const Eigen::Vector2d& b){
  return a.x()*b.y()-a.y()*b.x();
}
inline double panelArea(const TagImageQuad& q){
  double a=0;
  for(size_t i=0;i<4;++i)a+=panelCross(q[i],q[(i+1)%4]);
  return .5*a;
}
inline bool panelConvexQuad(const TagImageQuad& q,double min_edge,
                            double min_area,int width,int height){
  for(const auto& p:q){
    if(!p.allFinite())return false;
    if(width>0&&height>0&&(p.x()<0||p.y()<0||p.x()>=width||p.y()>=height))return false;
  }
  const double area=panelArea(q);
  if(!std::isfinite(area)||std::abs(area)<min_area)return false;
  const double sign=area>0?1.:-1.;
  for(size_t i=0;i<4;++i){
    const auto a=q[(i+1)%4]-q[i],b=q[(i+2)%4]-q[(i+1)%4];
    if(a.norm()<min_edge||sign*panelCross(a,b)<1e-9)return false;
  }
  return true;
}
inline bool panelPointInConvex(const Eigen::Vector2d& p,const TagImageQuad& q){
  const double sign=panelArea(q)>0?1.:-1.;
  for(size_t i=0;i<4;++i)
    if(sign*panelCross(q[(i+1)%4]-q[i],p-q[i])< -1e-8)return false;
  return true;
}
inline bool panelSegmentsIntersect(const Eigen::Vector2d& a,const Eigen::Vector2d& b,
                                    const Eigen::Vector2d& c,const Eigen::Vector2d& d){
  constexpr double eps=1e-9;
  const auto ab=b-a,cd=d-c;
  const double x1=panelCross(ab,c-a),x2=panelCross(ab,d-a);
  const double x3=panelCross(cd,a-c),x4=panelCross(cd,b-c);
  auto on=[](const Eigen::Vector2d& p,const Eigen::Vector2d& q,const Eigen::Vector2d& r){
    constexpr double e=1e-9;
    return r.x()>=std::min(p.x(),q.x())-e&&r.x()<=std::max(p.x(),q.x())+e&&
           r.y()>=std::min(p.y(),q.y())-e&&r.y()<=std::max(p.y(),q.y())+e;
  };
  if(((x1>eps&&x2< -eps)||(x1< -eps&&x2>eps))&&
     ((x3>eps&&x4< -eps)||(x3< -eps&&x4>eps)))return true;
  return (std::abs(x1)<=eps&&on(a,b,c))||(std::abs(x2)<=eps&&on(a,b,d))||
         (std::abs(x3)<=eps&&on(c,d,a))||(std::abs(x4)<=eps&&on(c,d,b));
}
inline bool panelPolygonsOverlap(const TagImageQuad& a,const TagImageQuad& b){
  for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)
    if(panelSegmentsIntersect(a[i],a[(i+1)%4],b[j],b[(j+1)%4]))return true;
  return panelPointInConvex(a[0],b)||panelPointInConvex(b[0],a);
}
inline bool solvePanelHomography(const TagImageQuad& src,const TagImageQuad& dst,
                                 Eigen::Matrix3d& H){
  Eigen::Matrix<double,8,8> A;
  Eigen::Matrix<double,8,1> b;
  for(int i=0;i<4;++i){
    const double x=src[size_t(i)].x(),y=src[size_t(i)].y();
    const double u=dst[size_t(i)].x(),v=dst[size_t(i)].y();
    A.row(2*i)<<x,y,1,0,0,0,-u*x,-u*y;b[2*i]=u;
    A.row(2*i+1)<<0,0,0,x,y,1,-v*x,-v*y;b[2*i+1]=v;
  }
  Eigen::FullPivLU<Eigen::Matrix<double,8,8>> lu(A);
  if(lu.rank()<8)return false;
  const Eigen::Matrix<double,8,1> h=lu.solve(b);
  if(!h.allFinite())return false;
  H<<h[0],h[1],h[2],h[3],h[4],h[5],h[6],h[7],1.;
  return H.allFinite()&&std::abs(H.determinant())>1e-12;
}
inline bool projectPanelPoint(const Eigen::Matrix3d& H,const Eigen::Vector2d& p,
                              Eigen::Vector2d& out){
  const Eigen::Vector3d q=H*Eigen::Vector3d(p.x(),p.y(),1.);
  if(!q.allFinite()||std::abs(q.z())<1e-9)return false;
  out={q.x()/q.z(),q.y()/q.z()};
  return out.allFinite();
}
// Layout points are measured metres in the fixed tag plane, origin at tag
// centre. Native AprilTag corner order must be physically rotation-verified.
inline TrPanelProjection projectTrPanelZones(
    const TagImageQuad& fixed_tag_corners_px,const PanelZoneLayout& zones_tag_m,
    double tag_edge_m,int image_width,int image_height,bool corner_order_verified,
    double min_tag_edge_px=8.,double min_tag_area_px=64.,
    double min_zone_edge_px=2.,double min_zone_area_px=16.){
  TrPanelProjection out;
  if(!corner_order_verified){out.reason="CORNER_ORDER_UNVERIFIED";return out;}
  if(image_width<16||image_height<16||image_width>8192||image_height>8192||
     !std::isfinite(tag_edge_m)||tag_edge_m<.01||tag_edge_m>1.||
     !std::isfinite(min_tag_edge_px)||min_tag_edge_px<=0||
     !std::isfinite(min_tag_area_px)||min_tag_area_px<=0||
     !std::isfinite(min_zone_edge_px)||min_zone_edge_px<=0||
     !std::isfinite(min_zone_area_px)||min_zone_area_px<=0){
    out.reason="INVALID_LAYOUT_CONFIG";return out;
  }
  if(!panelConvexQuad(fixed_tag_corners_px,min_tag_edge_px,min_tag_area_px,
                      image_width,image_height)){
    out.reason="INVALID_FIXED_TAG_QUAD";return out;
  }
  const double h=tag_edge_m*.5;
  const TagImageQuad tag_plane{{{-h,h},{h,h},{h,-h},{-h,-h}}};
  Eigen::Matrix3d H;
  if(!solvePanelHomography(tag_plane,fixed_tag_corners_px,H)){
    out.reason="DEGENERATE_TAG_HOMOGRAPHY";return out;
  }
  for(size_t i=0;i<4;++i){
    if(!panelConvexQuad(zones_tag_m[i],1e-5,1e-7,0,0)){
      out.reason="INVALID_ZONE_LAYOUT";return out;
    }
    for(size_t k=0;k<4;++k)if(!projectPanelPoint(H,zones_tag_m[i][k],out.image_zones[i][k])){
      out.reason="ZONE_PROJECTION_FAILED";return out;
    }
    if(!panelConvexQuad(out.image_zones[i],min_zone_edge_px,min_zone_area_px,
                        image_width,image_height)){
      out.reason="ZONE_OUTSIDE_OR_DEGENERATE";return out;
    }
    if(panelPolygonsOverlap(out.image_zones[i],fixed_tag_corners_px)){
      out.reason="ZONE_OVERLAPS_FIXED_TAG";return out;
    }
    for(size_t j=0;j<i;++j)if(panelPolygonsOverlap(out.image_zones[i],out.image_zones[j])){
      out.reason="LED_ZONES_OVERLAP";return out;
    }
  }
  out.valid=true;out.reason="PROJECTED_PANEL_ZONES";return out;
}
} // namespace nvwa

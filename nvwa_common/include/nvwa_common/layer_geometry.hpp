#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>
namespace nvwa {
using Footprint=std::vector<Eigen::Vector2d>;
struct LayerGeometry {
  Eigen::Vector3d center, bottom, top;
  Footprint bottom_xy, top_xy;
  double tilt_rad=0;
  double edge_m=0;
};
// R8 pose origin is the bottom-face center, not the geometric center.
// Geometry is inferred from a pose and nominal dimensions; never certify visibility here.
inline std::optional<LayerGeometry> layerGeometry(const Eigen::Isometry3d& map_object,
                                                 double edge) {
  const auto R=map_object.linear();
  if(!map_object.matrix().allFinite()||!std::isfinite(edge)||edge<=0||
     !(R.transpose()*R).isApprox(Eigen::Matrix3d::Identity(),1e-6)||
     std::abs(R.determinant()-1)>1e-6)return std::nullopt;
  LayerGeometry g;
  g.edge_m=edge;g.bottom=map_object.translation();
  g.center=map_object*Eigen::Vector3d(0,0,edge/2);
  g.top=map_object*Eigen::Vector3d(0,0,edge);
  g.tilt_rad=std::acos(std::clamp(R(2,2),-1.0,1.0));
  const double h=edge/2;
  for(const auto& p:Footprint{{-h,-h},{h,-h},{h,h},{-h,h}}){
    g.bottom_xy.push_back((map_object*Eigen::Vector3d(p.x(),p.y(),0)).head<2>());
    g.top_xy.push_back((map_object*Eigen::Vector3d(p.x(),p.y(),edge)).head<2>());
  }
  return g;
}
inline double cross2(const Eigen::Vector2d& a,const Eigen::Vector2d& b){
  return a.x()*b.y()-a.y()*b.x();
}
inline double footprintArea(const Footprint& p){
  double sum=0;
  for(size_t i=0;i<p.size();++i)sum+=cross2(p[i],p[(i+1)%p.size()]);
  return std::abs(sum)*.5;
}
// Sutherland-Hodgman clipping for convex, counter-clockwise face projections.
inline Footprint intersectFootprints(Footprint subject,const Footprint& clip){
  for(size_t i=0;i<clip.size()&&!subject.empty();++i){
    const Eigen::Vector2d a=clip[i],d=clip[(i+1)%clip.size()]-a;
    Footprint out;
    auto prev=subject.back();
    double dp=cross2(d,prev-a);
    for(const auto& cur:subject){
      const double dc=cross2(d,cur-a);
      if((dp>=0)!=(dc>=0)){
        const double denom=dp-dc;
        if(std::abs(denom)>1e-15)out.push_back(prev+(dp/denom)*(cur-prev));
      }
      if(dc>=0)out.push_back(cur);
      prev=cur;dp=dc;
    }
    subject=std::move(out);
  }
  return subject;
}
struct LayerContact {
  Eigen::Vector2d offset_xy;
  double vertical_gap_m=0, overlap_m2=0, support_ratio=0;
  bool within_limits=false;
};
// Projected geometric screening only: not a physical contact/stability certificate.
inline std::optional<LayerContact> measureLayerContact(
    const Eigen::Isometry3d& lower,double lower_edge,
    const Eigen::Isometry3d& upper,double upper_edge,
    double max_tilt_rad=.0872664626,double max_gap_m=.025,double min_support_ratio=.65){
  if(!std::isfinite(max_tilt_rad)||max_tilt_rad<0||max_tilt_rad>=1.57079632679||
     !std::isfinite(max_gap_m)||max_gap_m<0||
     !std::isfinite(min_support_ratio)||min_support_ratio<=0||min_support_ratio>1)
    return std::nullopt;
  const auto a=layerGeometry(lower,lower_edge),b=layerGeometry(upper,upper_edge);
  if(!a||!b||a->tilt_rad>max_tilt_rad||b->tilt_rad>max_tilt_rad)return std::nullopt;
  LayerContact c;
  c.offset_xy=(b->bottom-a->top).head<2>();
  c.vertical_gap_m=b->bottom.z()-a->top.z();
  const double area=footprintArea(b->bottom_xy);
  if(area<=1e-12)return std::nullopt;
  c.overlap_m2=footprintArea(intersectFootprints(b->bottom_xy,a->top_xy));
  c.support_ratio=std::clamp(c.overlap_m2/area,0.0,1.0);
  // Bound the height mismatch across the upper footprint, not just its center.
  const auto na=lower.linear().col(2),nb=upper.linear().col(2);
  double worst_gap=0;
  for(const auto& xy:b->bottom_xy){
    const double za=a->top.z()-na.head<2>().dot(xy-a->top.head<2>())/na.z();
    const double zb=b->bottom.z()-nb.head<2>().dot(xy-b->bottom.head<2>())/nb.z();
    worst_gap=std::max(worst_gap,std::abs(zb-za));
  }
  c.within_limits=worst_gap<=max_gap_m&&c.support_ratio>=min_support_ratio;
  return c;
}
}

#pragma once
#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>
namespace nvwa::geometry {
using Polygon=std::vector<Eigen::Vector2d>;
inline std::vector<Eigen::Vector2d> projectXY(
    const std::array<Eigen::Vector3d,8>& object_corners,
    const Eigen::Isometry3d& map_object) {
  std::vector<Eigen::Vector2d> result;
  for(const auto& p:object_corners) result.emplace_back((map_object*p).head<2>());
  return result;
}
// Conservative polygon containment: *convex* green region only.
// Distance from edges >= margin, CCW or CW polygon accepted.
inline bool convexRegionContains(const Polygon& green, const Polygon& projected,
                                 double margin=0.0) {
  if(green.size()<3 || projected.empty() || margin<0) throw std::invalid_argument("polygon");
  double area=0;
  for(size_t i=0;i<green.size();++i){
    const auto& a=green[i];const auto& b=green[(i+1)%green.size()];
    if(!a.allFinite() || (b-a).norm()<1e-9) throw std::invalid_argument("degenerate green");
    area+=a.x()*b.y()-b.x()*a.y();
  }
  if(std::abs(area)<1e-10) throw std::invalid_argument("zero area");
  double sign=area>0?1.0:-1.0;
  for(size_t i=0;i<green.size();++i){
    Eigen::Vector2d e=green[(i+1)%green.size()]-green[i];
    for(const auto& p:projected){
      if(!p.allFinite()) throw std::invalid_argument("nan");
      Eigen::Vector2d d=p-green[i];
      double sd=sign*(e.x()*d.y()-e.y()*d.x())/e.norm();
      if(sd < margin-1e-9) return false;
    }
  }
  return true;
}
} // namespace nvwa::geometry::geometry

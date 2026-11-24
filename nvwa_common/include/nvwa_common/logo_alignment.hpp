#pragma once
#include <Eigen/Core>
#include <array>
#include <cmath>
#include <optional>
namespace nvwa {
inline bool validLogoTargetPixel(double value){
  return std::isfinite(value)&&(value==-1.0||value>=0.0);
}
// Ordered corners of a convex logo quadrilateral in ORIGINAL image pixels.
// Perspective preserves line incidence, so diagonal intersection gives the
// projection of the physical rectangle center (unlike averaging vertices).
inline std::optional<Eigen::Vector2d> logoCenter(
    const std::array<Eigen::Vector2d,4>& p,double width,double height){
  if(!std::isfinite(width)||!std::isfinite(height)||width<=0||height<=0)return std::nullopt;
  auto cross=[](const Eigen::Vector2d& a,const Eigen::Vector2d& b){return a.x()*b.y()-a.y()*b.x();};
  double winding=0,area=0;
  for(int i=0;i<4;++i){
    if(!p[i].allFinite()||p[i].x()<0||p[i].y()<0||p[i].x()>=width||p[i].y()>=height)return std::nullopt;
    const double turn=cross(p[(i+1)%4]-p[i],p[(i+2)%4]-p[(i+1)%4]);
    if(!std::isfinite(turn)||std::abs(turn)<1e-6||(i&&turn*winding<=0))return std::nullopt;
    winding=turn;area+=cross(p[i],p[(i+1)%4]);
  }
  if(std::abs(area)<200)return std::nullopt;
  const Eigen::Vector2d a=p[2]-p[0],b=p[3]-p[1];
  const double det=cross(a,b);if(std::abs(det)<1e-6)return std::nullopt;
  const double t=cross(p[1]-p[0],b)/det,s=cross(p[1]-p[0],a)/det;
  if(t<=0||t>=1||s<=0||s>=1)return std::nullopt;
  return Eigen::Vector2d(p[0]+t*a);
}
}

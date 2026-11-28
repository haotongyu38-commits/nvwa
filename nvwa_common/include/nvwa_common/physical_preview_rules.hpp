#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
namespace nvwa {
namespace v3_material {
// V3 (September 2026), definitions 10-12, 3.5.1/2/6/7/8.
// Metres; these are nominal rule dimensions, not acceptance tolerances.
inline constexpr double base_edge=.350;
inline constexpr double top_edge=.200;
inline constexpr double color_half=top_edge/2.;
inline constexpr double tower_height=2*base_edge+top_edge;
inline constexpr double site_edge=.500;
inline constexpr int full_layers=3;
}
// Metric rules are proposal gates, not proof that an unseen face exists.
inline bool nearSize(double v,double size,double tolerance=.035){
  return std::isfinite(v)&&std::abs(v-size)<=tolerance;
}
inline bool splitTopHalves(double a,double b,double full,double width,double gap,double angle){
  return nearSize(a,v3_material::color_half,.035)&&nearSize(b,v3_material::color_half,.035)&&nearSize(full,v3_material::top_edge,.035)&&
    nearSize(width,v3_material::top_edge,.035)&&std::abs(gap)<=.018&&std::abs(angle)<=8.;
}
inline int stackedBaseCount(double height,double width,bool bottom_clipped){
  if(!nearSize(width,v3_material::base_edge,.045)||!std::isfinite(height))return 0;
  if(nearSize(height,2*v3_material::base_edge,.06))return 2;
  if(bottom_clipped&&height>=.42&&height<.64)return 2;
  return 0;
}
// Full visible stack: use measured overall height to estimate the shared
// seam (equal nominal layers); cropped stack: anchor at nominal upper layer.
// The seam is a hypothesis, not an observed boundary.
inline double stackedUpperHeight(double height,double width,bool bottom_clipped){
  if(stackedBaseCount(height,width,bottom_clipped)!=2)return 0.;
  return bottom_clipped?v3_material::base_edge:height*.5;
}
inline int colorAxisDirection(double degrees){
  if(!std::isfinite(degrees)||degrees<0||degrees>180)return -1;
  if(degrees<=15.)return 0;
  if(degrees>=165.)return 2;
  return std::abs(degrees-90.)<=15.?1:-1;
}
struct LocalLayerMetric {
  double x=0,z=0,lo=0,hi=0,edge=0;
  int cls=-1;
  bool inferred=false;
};
inline bool localLayerContact(const LocalLayerMetric& lower,const LocalLayerMetric& upper){
  return lower.cls>=0&&lower.cls<2&&upper.cls>=0&&upper.cls<=2&&
    nearSize(lower.edge,v3_material::base_edge,.001)&&nearSize(upper.edge,upper.cls==2?v3_material::top_edge:v3_material::base_edge,.001)&&
    std::abs(lower.hi-upper.lo)<=.045&&
    std::hypot(lower.x-upper.x,lower.z-upper.z)<=.085&&
    std::abs((lower.hi-lower.lo)-lower.edge)<.001&&
    std::abs((upper.hi-upper.lo)-upper.edge)<.001;
}
}

#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
namespace nvwa {
// Metric rules are proposal gates, not proof that an unseen face exists.
inline bool nearSize(double v,double size,double tolerance=.035){
  return std::isfinite(v)&&std::abs(v-size)<=tolerance;
}
inline bool splitTopHalves(double a,double b,double full,double width,double gap,double angle){
  return nearSize(a,.10,.035)&&nearSize(b,.10,.035)&&nearSize(full,.20,.035)&&
    nearSize(width,.20,.035)&&std::abs(gap)<=.018&&std::abs(angle)<=8.;
}
inline int stackedBaseCount(double height,double width,bool bottom_clipped){
  if(!nearSize(width,.35,.045)||!std::isfinite(height))return 0;
  if(nearSize(height,.70,.06))return 2;
  if(bottom_clipped&&height>=.42&&height<.64)return 2;
  return 0;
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
    nearSize(lower.edge,.35,.001)&&nearSize(upper.edge,upper.cls==2?.20:.35,.001)&&
    std::abs(lower.hi-upper.lo)<=.045&&
    std::hypot(lower.x-upper.x,lower.z-upper.z)<=.085&&
    std::abs((lower.hi-lower.lo)-lower.edge)<.001&&
    std::abs((upper.hi-upper.lo)-upper.edge)<.001;
}
}

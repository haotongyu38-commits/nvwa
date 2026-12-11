#pragma once
#include <cmath>
namespace nvwa { namespace b130_display {
// A historical nominal CAD must agree with the CURRENT detector size group.
// Unknown class is not sufficient evidence to borrow a different size.
inline bool coastCompatible(int observed_class,int track_class,double edge){
  if(!std::isfinite(edge))return false;
  if(observed_class==2)return edge>=.165&&edge<=.235;
  if(observed_class==0||observed_class==1)
    return edge>=.30&&edge<=.40&&
      (!(track_class==0||track_class==1)||track_class==observed_class);
  return false;
}
// Distinct 200mm top / 350mm upper base can touch. Nominal inferred CAD
// surfaces can overlap slightly due to the independent fits. Only use this
// exception for an independently measured TOP and an inferred upper BASE;
// it is NOT a measurement/assembly/contact certificate.
// All values are in metres and expressed along the current base axes.
inline bool topContact(double rise,double lateral_x,double lateral_y,double top_up_radius){
  return std::isfinite(rise)&&std::isfinite(lateral_x)&&std::isfinite(lateral_y)&&
    std::isfinite(top_up_radius)&&top_up_radius>=.099&&top_up_radius<=.174&&
    rise>=.235&&rise<=.36&&std::abs(lateral_x)<=.175&&std::abs(lateral_y)<=.175&&
    .175+top_up_radius-rise<=.04;
}
}} // namespace

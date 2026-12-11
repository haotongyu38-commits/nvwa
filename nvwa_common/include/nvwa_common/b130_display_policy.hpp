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
// Independent nominal BASE fits can share a contact surface. This is
// display-only: an inferred layer is not measured or task-authorized.
// Use the current stack's vertical axis and the other cube's actual
// projected half extent, not the camera image Y coordinate.
inline bool baseContact(double rise,double lateral_x,double lateral_y,double other_up_radius){
  if(!std::isfinite(rise)||!std::isfinite(lateral_x)||!std::isfinite(lateral_y)||
     !std::isfinite(other_up_radius))return false;
  const double d=std::abs(rise);
  return other_up_radius>=.15&&other_up_radius<=.23&&
    d>=.315&&d<=.39&&std::abs(lateral_x)<=.175&&std::abs(lateral_y)<=.175&&
    .175+other_up_radius-d<=.035;
}
}} // namespace

#pragma once
// Range-aware depth noise tolerances, shared by every measured-geometry stage.
//
// This is a bounded engineering model of stereo/active depth noise, not a
// calibrated sensor uncertainty and not a relaxed physical size gate. It is
// fitted so that the historical fixed constants remain in force for the whole
// near range: at or below ~1.37 m the band is exactly 6 mm, so every predicate
// that consumes it is bit-identical to the previous fixed-constant behaviour.
// Beyond that the accepted normal noise grows with range squared and saturates
// at the 24 mm ceiling already used by the far-mask fallback. Structure,
// side/corner support counts, CAD coverage ratios and the 25 mm physical size
// tolerance are never scaled here: only the depth noise tolerances are.
#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Core>

namespace nvwa {
// Accepted normal-axis depth noise at range z metres.
inline double rangeDepthBand(double z){
  if(!std::isfinite(z)||z<=0.)return .006;
  return std::clamp(.0032*z*z,.006,.024);
}
// Plane residual acceptance derived from a band. The historical 6 mm constant
// is retained up to the 10 mm band so near-range acceptance does not move.
inline double rangePlaneRmsFromBand(double band){
  if(!std::isfinite(band)||!(band>.010))return .006;
  return std::min(.012,.70*band);
}
// Support width for a boundary test whose fixed near-range value is `baseline`.
inline double rangeSupportWidth(double band,double baseline){
  return std::max(baseline,band);
}
inline double medianDepth(const std::vector<Eigen::Vector3d>& points){
  if(points.empty())return -1.;
  std::vector<double> z;
  z.reserve(points.size());
  for(const auto& p:points)if(p.allFinite())z.push_back(p.z());
  if(z.empty())return -1.;
  const size_t mid=z.size()/2;
  std::nth_element(z.begin(),z.begin()+long(mid),z.end());
  return z[mid];
}
} // namespace nvwa

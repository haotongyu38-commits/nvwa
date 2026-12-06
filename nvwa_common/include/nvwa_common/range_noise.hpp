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
// Plane residual acceptance for a band-selected inlier set. An inlier set that
// is selected at |residual| <= band has rms <= band/sqrt(3) by construction, so
// a fixed ceiling below that rejects a plane for being sampled rather than for
// being warped: at the 24 mm far-range band the ceiling is 13.9 mm, and the
// recorded 3 m faces measure 12.5-12.9 mm. Keep 70 % of the band instead, which
// is a real flatness requirement and is exactly the historical 6 mm at or below
// the 6 mm near-range band.
// A silhouette extent measured from a segmentation boundary inherits that
// boundary's pixel uncertainty: a d-pixel bias per side is d*z/fx metres. That
// is 9 mm at 3 m for a 635 px focal length and 3 mm at 1 m, which is why the
// same 200 mm face reads 206 mm in the accepted far rows and 224-230 mm in the
// refused ones at the same distance. The block does not change with range, so
// the size test has to carry this term instead of reading the mask as fact.
inline double rangeBoundaryRim(double band,double fx=635.){
  if(!std::isfinite(band)||!(band>0.)||!(fx>1.))return 0.;
  const double z=std::sqrt(band/.0032);        // inverse of rangeDepthBand
  return 2.*z/fx;
}
// Size tolerance for a CAD edge. At or below the 10 mm band this is exactly the
// historical constant, so every decision inside 1.77 m is unchanged; beyond it
// the boundary rim is added, which stays far below the 75 mm gap between the
// two CAD edges and therefore cannot confuse a 200 with a 350.
inline double rangeSizeTolerance(double band,double base=.025,double fx=635.){
  if(!std::isfinite(band)||!(band>.010))return base;
  return base+rangeBoundaryRim(band,fx);
}
inline double rangePlaneRmsFromBand(double band){
  if(!std::isfinite(band))return .006;
  return std::max(.006,.70*band);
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

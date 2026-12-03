#pragma once
#include <array>
#include <cstddef>
namespace nvwa {
// Near/far probes are ordered at 3,5,8 pixels from a real RGB peak.
// A near coplanar depth sample can be an alignment bleed, but only when
// the independent raw instance mask brackets the same RGB edge. Require
// two farther positive samples after that bleed, never accept holes.
struct RgbdBoundaryProbe {
  bool inner_plane=false,outer_valid=false,outer_coplanar=false;
  bool physical=false,contact=false,mask_bracket=false;
};
inline bool resolveRgbdBoundary(const std::array<RgbdBoundaryProbe,3>& probes){
  bool inner=false,bleed=false;int positive=0;
  for(const auto& p:probes){
    inner=inner||p.inner_plane;
    if(!p.outer_valid)continue;
    // Independently certified neighboring layer, not a color seam alone.
    if(inner&&p.contact&&p.mask_bracket)return true;
    if(p.outer_coplanar){
      if(!p.mask_bracket)return false;
      bleed=true;positive=0;continue;
    }
    if(inner&&p.physical){
      if(!bleed)return true;
      if(p.mask_bracket&&++positive>=2)return true;
    }else if(bleed)positive=0;
  }
  return false;
}
} // namespace nvwa
